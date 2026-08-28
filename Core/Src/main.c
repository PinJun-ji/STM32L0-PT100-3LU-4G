/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 三路 PT100 温度采集 + 4G 上报
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  *
  * 一轮工作流程(周期由 report_period_s 决定，默认 5 分钟)：
  *   1) 给 4G 模块上电(PB2)，让它在后台 boot + 注网；
  *   2) 与之并行：给三片 JHM1203 上电(PA12)，三路软件 I2C 并发采一次温度，
  *      采完立刻释放 I2C 引脚并断电；
  *   3) 打开电池分压支路(PB1)测电池电压，测完立刻关断；
  *   4) 等 4G 注网就绪 -> 建 TCP -> 上报三路温度+电池+次数+CSQ -> 下行接收窗
  *      -> 关连接 -> 给 4G 断电；
  *   5) MCU 进 STOP，靠 RTC 唤醒定时器睡到本轮周期结束。
  *
  * 省电要点：整轮只有 4G 上报这一段是大电流，其余时间 4G 断电、传感器断电、
  * MCU 停在 STOP(μA 级)；所有对外引脚在断电前都释放为模拟输入，避免倒灌。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "rtc.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "at_analysis.h"
#include "bat_voltage.h"
#include "report_cfg.h"
#include "debug_cfg.h"
#include "JHM1203.h"
#include "virtual_iic.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 默认上报周期(秒)：从一次 4G 发送开始 -> 下一次发送开始的间隔，
 * 仅在 EEPROM 中没有平台下发过的周期记录时使用。运行中的实际周期见
 * main() 里的 report_period_s：平台经 Modbus 写 0x000A(秒)可随时改，
 * 断电由 EEPROM 保持(report_cfg.c)。
 * 主循环用 HAL_GetTick() 量一次的有源耗时，扣除后再进 STOP。
 * RTC WUT (CK_SPRE_16BITS) 取值范围 1..65535 s。 */
#define REPORT_PERIOD_SECONDS      299U

/* 上电配置阶段时长(ms)：上电后这段时间内不进休眠、连续"上报+接收窗"循环
 * 保持在线，等平台下发上报周期；收到即提前结束，超时按当前周期进正常循环。
 * 注意不能改成"抱着连接静默等"：平台按最近有无上报判在离线，静默即离线，
 * 且空闲 TCP 可能被运营商 NAT 掐断，反而收不到下发。 */
#define BOOT_CFG_DURATION_MS       600000U

/* 4G 模块冷启动等待上限(ms)：本板 D/P 通路未贴 R5，模块每轮都要重新上电、
 * boot 并注网。弱信号下注网可能几十秒，这里给足 60s；提前注册成功即返回。 */
#define MODULE_BOOT_TIMEOUT_MS     60000U

/* JHM1203 上电到可通信的稳定时间(ms)。手册建议数百 ms，取 500ms 留余量。 */
#define JHM_POWER_ON_DELAY_MS      500U

/* 三路温度采集的整体兜底超时(ms)：单路状态机自带 600ms 忙超时，
 * 三路并发推进，正常 200~600ms 出全部结果。 */
#define JHM_READ_ALL_TIMEOUT_MS    2000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* 上报协议的通道数(at_analysis.h)必须与驱动的通道数(JHM1203.h)一致，
 * 否则上行帧长度、Modbus 遥测寄存器映射都会错位。 */
#if (TEMP_CH_NUM != JHM_CH_NUM)
#error "TEMP_CH_NUM (at_analysis.h) must match JHM_CH_NUM (JHM1203.h)"
#endif

/* 三路温度(0.1℃)。无效路(未接传感器/采集失败)保持 TEMP_INVALID_VALUE，
 * 不沿用上一轮的旧值——把陈旧数据当新鲜数据上报比直接标无效更危险。 */
static int16_t g_temp10[TEMP_CH_NUM] = {TEMP_INVALID_VALUE,
                                        TEMP_INVALID_VALUE,
                                        TEMP_INVALID_VALUE};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Enter_Stop_Mode(uint32_t seconds);
static void Startup_Action(void);
static uint8_t Startup_CheckCalibrationKey(void);
static void EnterCalibrationMode(void);
static void Sensor_ReadAll(void);
static uint16_t Battery_ReadOnce(void);
static void Modem_PowerOn(void);
static void Modem_PowerOff(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 上电闪一下 LED，作为"程序已跑起来"的现场指示 */
static void Startup_Action(void)
{
  MX_GPIO_JH_Init();
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
}

/* 上电 3s 内按住 KEY1 -> 进标定模式(见 EnterCalibrationMode)。
 * 必须在 MX_GPIO_Init 之前调用：那之后 4G/传感器电源脚才被真正配置。 */
static uint8_t Startup_CheckCalibrationKey(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint32_t start_tick;

  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitStruct.Pin = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY1_GPIO_Port, &GPIO_InitStruct);

  Startup_Action();

  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < 3000U)
  {
    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET)
    {
      return 1U;
    }
  }

  return 0U;
}

/* 标定模式：给三片 JHM1203 持续供电、把三组 I2C 引脚全部让出为高阻输入，
 * 由外部标定工装直接接管 CN3/CN5/CN7 上的 I2C 总线对芯片做零点/量程标定。
 * 此模式下 MCU 不再驱动任何总线，LED 常亮提示，退出请断电重启。 */
static void EnterCalibrationMode(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 4G 与电池分压支路保持关断，只给传感器供电 */
  HAL_GPIO_WritePin(GPIOB, POWER_BAT_Pin | POWER_4G_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = POWER_BAT_Pin | POWER_4G_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  MX_GPIO_JH_Init();
  HAL_GPIO_WritePin(POWER_1203_GPIO_Port, POWER_1203_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);

  /* 三组 I2C(PB6/PB7、PB10/PB11、PB12/PB13)全部让出为浮空输入 */
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_10 | GPIO_PIN_11
                      | GPIO_PIN_12 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  RPD_DEBUG_PRINTF("[CAL] calibration mode: 1203 powered, I2C released\r\n");

  while (1)
  {
    HAL_Delay(100);
  }
}

/* 采集三路 PT100：上电 -> 总线恢复 -> 并发采集 -> 释放引脚 -> 断电。
 * 结果写入 g_temp10，失败的通道填 TEMP_INVALID_VALUE。 */
static void Sensor_ReadAll(void)
{
  int16_t temp_raw[JHM_CH_NUM] = {0};
  uint8_t valid[JHM_CH_NUM] = {0};
  uint8_t ch;
  uint8_t ok_cnt;

  MX_GPIO_JH_Init();
  HAL_GPIO_WritePin(POWER_1203_GPIO_Port, POWER_1203_Pin, GPIO_PIN_SET);
  HAL_Delay(20);

  /* 先恢复总线再初始化：上一轮如果在传输中途断电，从机可能把 SDA 拉死 */
  for (ch = 0; ch < JHM_CH_NUM; ch++)
  {
    JH_bus_recover(ch);
  }
  JH_init();
  HAL_Delay(JHM_POWER_ON_DELAY_MS);

  ok_cnt = JHM_read_all(temp_raw, valid, JHM_READ_ALL_TIMEOUT_MS);
  (void)ok_cnt;   /* 关调试时 RPD_DEBUG_PRINTF 编译为空，避免"设了没用"告警 */

  /* 先释放 I2C 脚为模拟输入，再断传感器电：否则引脚上的高电平会经已断电
   * 芯片的钳位二极管倒灌供电、白白漏电。 */
  JH_deinit();
  HAL_GPIO_WritePin(POWER_1203_GPIO_Port, POWER_1203_Pin, GPIO_PIN_RESET);

  for (ch = 0; ch < TEMP_CH_NUM; ch++)
  {
    if (valid[ch])
    {
      g_temp10[ch] = (int16_t)(temp_raw[ch] + TEMPRETURE_ADJ * 10);
    }
    else
    {
      /* 不沿用上一轮旧值：宁可让平台看到"无效"，也不上报陈旧温度 */
      g_temp10[ch] = TEMP_INVALID_VALUE;
    }
  }

  RPD_DEBUG_PRINTF("[PT100] %u/%u ok: T1=%d T2=%d T3=%d (0.1C)\r\n",
                   ok_cnt, (unsigned)TEMP_CH_NUM,
                   g_temp10[0], g_temp10[1], g_temp10[2]);
}

/* 测一次电池电压(单位 0.01V)：接通分压支路 -> 采样 -> 立刻断开。 */
static uint16_t Battery_ReadOnce(void)
{
  uint16_t bat;

  MX_GPIO_BAT_Init();
  HAL_GPIO_WritePin(POWER_BAT_GPIO_Port, POWER_BAT_Pin, GPIO_PIN_SET);
  HAL_Delay(30);   /* 分压网络建立时间，ADC 采样本身只需要几十 μs */
  bat = get_bat_voltage();
  HAL_GPIO_WritePin(POWER_BAT_GPIO_Port, POWER_BAT_Pin, GPIO_PIN_RESET);

  if (bat < BAT_LOW_VOLTAGE)
  {
    RPD_DEBUG_PRINTF("[BAT] low battery: %u (0.01V)\r\n", bat);
  }
  return bat;
}

/* 给 4G 模块上电，并把 USART2 通道建起来。
 * 顺序：先建串口再上电——模块 boot 期间就会往串口吐 URC，早一点挂上接收
 * 不会丢首帧；反过来先上电后建串口则可能漏掉模块的启动信息。 */
static void Modem_PowerOn(void)
{
  MX_USART2_UART_Init();
  at_uart_init();      /* 清空 AT 接收环形缓冲 */
  uart_idle_init();    /* 挂上 IDLE + DMA 接收 */

  HAL_GPIO_WritePin(POWER_4G_GPIO_Port, POWER_4G_Pin, GPIO_PIN_SET);
#if RPD_4G_DP_FITTED
  HAL_GPIO_WritePin(POWER_4G_DP_GPIO_Port, POWER_4G_DP_Pin, POWER_4G_DP_WAKE_LEVEL);
#endif
}

/* 关 4G 模块。必须先 DeInit 串口再断电：HAL_UART_DeInit 会把 PA2/PA3 释放
 * 为模拟输入，否则 TX 上的高电平会经已断电模块 RX 的钳位二极管倒灌供电，
 * 模块半死不活地耗电、下一轮上电还可能起不来。 */
static void Modem_PowerOff(void)
{
  HAL_UART_DeInit(&huart2);
#if RPD_4G_SLEEP_ENABLE
  /* D/P 睡眠路线(需补焊 R5)：保持供电与注网，仅拉 D/P 进慢时钟睡眠 */
  HAL_GPIO_WritePin(POWER_4G_DP_GPIO_Port, POWER_4G_DP_Pin, POWER_4G_DP_SLEEP_LEVEL);
#else
  /* 本板默认路线：直接切断模块电源，待机电流降到 0 */
  HAL_GPIO_WritePin(POWER_4G_GPIO_Port, POWER_4G_Pin, GPIO_PIN_RESET);
  /* 留出掉电时间：上电配置阶段是"断电后立刻又上电"，模块电源电容没放干净
   * 的话下一轮会起不来(或起来后 AT 不响应)。稳态下这段延时被随后的休眠
   * 吸收，不影响周期精度。 */
  HAL_Delay(500);
#endif
}

/**
  * @brief Enter STOP mode with the main regulator in low-power mode and wake
  *        after `seconds` via the RTC wake-up timer (CK_SPRE = 1 Hz, so the
  *        argument is exactly the sleep time in seconds, range 1..65535).
  *
  *        On wake: re-arm the 4MHz HSI/4 system clock (STOP drops us back to
  *        MSI), resume SysTick and re-calibrate the ADC. GPIO state and other
  *        peripheral registers survive STOP.
  *
  *        进 STOP 时 USART2 已由 Modem_PowerOff() 关掉(引脚释放、时钟与中断
  *        关闭)，下一轮由 Modem_PowerOn() 重建——DMA 为 NORMAL 模式，跨 STOP
  *        会停在 transfer-done 不再续传，本来也必须重建。
  */
static void Enter_Stop_Mode(uint32_t seconds)
{
  /* SysTick would otherwise wake us every 1 ms. */
  HAL_SuspendTick();

  /* Arm the wake-up timer; clear any pending flags first. */
  __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, seconds,
                                  RTC_WAKEUPCLOCK_CK_SPRE_16BITS) != HAL_OK)
  {
    Error_Handler();
  }

  /* Sleep. WFI returns when the wake-up timer fires (or any other IRQ). */
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

  /* ---- woke up ---- */
  HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
  SystemClock_Config();   /* 4MHz HSI/4 back up (STOP exit lands on MSI). */
  HAL_ResumeTick();
  adc_init();             /* re-calibrate ADC after STOP exit. */
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint16_t bat_voltage = 0;
  /* 当前生效的上报周期(秒)：上电从 EEPROM 取平台下发过的值，无则用默认；
   * 运行中平台写 0x000A 下发新周期，校验后立即生效并存 EEPROM。 */
  uint32_t report_period_s = REPORT_PERIOD_SECONDS;
  /* 上电配置阶段：置位期间主循环不进休眠、连续上报保持在线，
   * 等平台下发周期；收到有效周期或超时(BOOT_CFG_DURATION_MS)后清零。 */
  uint8_t boot_cfg_wait = 1;
  uint32_t boot_cfg_start_ms = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  RPD_DEBUG_INIT();
  RPD_DEBUG_PRINTF("\r\n[SYS] 3-ch PT100 -> 4G, boot\r\n");

  /* 按住 KEY1 上电进标定模式(不返回) */
  if (Startup_CheckCalibrationKey() != 0U)
  {
    EnterCalibrationMode();
  }
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC_Init();
  MX_RTC_Init();
  /* USART2 不在这里初始化：它随 4G 模块一起上下电，由 Modem_PowerOn/Off 管理 */

  /* USER CODE BEGIN 2 */
  adc_init();          /* ADC 上电校准 */
  MX_GPIO_4G_Init();   /* PB2(4G 电源)配置为输出，默认关断 */

  bat_voltage = Battery_ReadOnce();
  RPD_DEBUG_PRINTF("[BAT] boot voltage: %u (0.01V)\r\n", bat_voltage);

  /* ---- 上电配置阶段 ----
   * 周期取值优先级：平台本次下发 > EEPROM 记录 > 默认值。
   * 阶段内(10min)不进休眠，连续"上报 + 接收窗"循环：设备每轮都有新上报，
   * 平台持续判在线、随时可下发上报周期(写 0x000A，单位秒)；
   * 收到即结束该阶段进入该周期的定时上报，超时则按已生效的周期运行。 */
  {
    uint16_t saved_period = report_period_load();
    if (saved_period >= REPORT_PERIOD_MIN_S)
    {
      report_period_s = saved_period;
      RPD_DEBUG_PRINTF("[CFG] period from EEPROM: %u s\r\n", saved_period);
    }
    else
    {
      RPD_DEBUG_PRINTF("[CFG] no saved period, use default %u s\r\n",
                       (uint16_t)REPORT_PERIOD_SECONDS);
    }
    /* 把生效周期回填 Modbus 0x000A：寄存器缓存重上电清零，不回填的话
     * 平台此后读 0x000A 会得到 0，与设备实际周期不一致。 */
    modbus_set_cfg_reg(MODBUS_REG_REPORT_PERIOD, (uint16_t)report_period_s);
  }
  boot_cfg_start_ms = HAL_GetTick();
  RPD_DEBUG_PRINTF("[CFG] boot config phase: keep online %u min, waiting period\r\n",
                   (uint16_t)(BOOT_CFG_DURATION_MS / 60000U));
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 本轮有源相位起始时间，用于在结尾扣除耗时、保持固定上报周期 */
    uint32_t cycle_start_ms = HAL_GetTick();

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);

    /* 1) 先给 4G 模块上电(顺带重建 USART2)，让它的 boot + 注网(数秒~数十秒)
     *    与后面的传感器采集、电池采集重叠，不必串行等待。 */
    Modem_PowerOn();

    /* 2) 三路 PT100 采集(约 0.5~1s) */
    Sensor_ReadAll();

    /* 3) 电池电压 */
    bat_voltage = Battery_ReadOnce();

    /* 4) 等模块注网就绪后上报。就绪判定失败也照常往下走：send_4g_module()
     *    自己还有 AT/MIPOPEN 的重试与失败清理，且失败会打印具体步骤。 */
    if (wait_4g_network(MODULE_BOOT_TIMEOUT_MS) == 0)
    {
      RPD_DEBUG_PRINTF("[4G] network not ready in %u ms, try anyway\r\n",
                       (unsigned)MODULE_BOOT_TIMEOUT_MS);
    }
#if RPD_4G_SLEEP_ENABLE
    /* D/P 睡眠路线(本板需补焊 R5)：注网后使能模块慢时钟睡眠，
     * 之后靠 D/P 电平进出休眠、保持注网。 */
    if (enable_4g_sleep() == 0)
    {
      RPD_DEBUG_PRINTF("[4G] enable sleep FAILED, check AT cmd for this module\r\n");
    }
#endif

    /* 上电配置阶段(boot_cfg_wait=1)接收窗用满 60s 保配置成功率；稳态传 0，
     * 接收窗平台静默即提前关窗，避免 60s 窗把上报周期顶到 60s。 */
    send_4g_module(g_temp10, bat_voltage, boot_cfg_wait);

    /* 5) 平台若在本轮接收窗口内下发了新上报周期(写 0x000A，单位秒)：
     *    校验后立即生效(下面睡眠时长直接按新周期算)，并存 EEPROM 断电保持。 */
    {
      uint16_t new_period = 0;
      if (modbus_take_period_update(&new_period))
      {
        if (new_period >= REPORT_PERIOD_MIN_S)
        {
          report_period_s = new_period;
          boot_cfg_wait = 0;    /* 收到平台周期，上电配置阶段完成 */
          if (report_period_save(new_period))
          {
            RPD_DEBUG_PRINTF("[CFG] period set to %u s, saved to EEPROM\r\n", new_period);
          }
          else
          {
            RPD_DEBUG_PRINTF("[CFG] period set to %u s, EEPROM save FAILED\r\n", new_period);
          }
        }
        else
        {
          RPD_DEBUG_PRINTF("[CFG] period %u s < min %u s, ignored\r\n",
                           new_period, (uint16_t)REPORT_PERIOD_MIN_S);
          /* 拒收后寄存器缓存里残留的是平台写入的非法值，回写实际生效
           * 周期，平台复读 0x000A 即可发现下发未生效。 */
          modbus_set_cfg_reg(MODBUS_REG_REPORT_PERIOD, (uint16_t)report_period_s);
        }
      }
    }

    /* 6) 关 4G(先释放串口引脚再断电)。本板 D/P 通路未贴 R5，断电是唯一能把
     *    模块电流降到 0 的手段；下一轮开头重新上电并注网。 */
    Modem_PowerOff();

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);

    /* 上电配置阶段：不休眠，立即开始下一轮上报保持在线。阶段内从未进过
     * STOP，SysTick 未停摆，阶段时长可直接用 HAL_GetTick() 量。 */
    if (boot_cfg_wait)
    {
      if ((HAL_GetTick() - boot_cfg_start_ms) < BOOT_CFG_DURATION_MS)
      {
        continue;
      }
      boot_cfg_wait = 0;
      RPD_DEBUG_PRINTF("[CFG] boot config phase timeout, period %u s\r\n",
                       (uint16_t)report_period_s);
    }

    /* 计算本轮有源耗时(ms)，睡眠"周期 - 有源耗时"。
     * HAL_GetTick() 由 SysTick 驱动，STOP 模式下停摆，所以这里量到的只是有源时间。
     * 若本轮耗时已超过周期，最小睡 1s(WUT 下限)。 */
    {
      uint32_t elapsed_ms = HAL_GetTick() - cycle_start_ms;
      uint32_t sleep_seconds;

      if (elapsed_ms + 1000U >= report_period_s * 1000U)
      {
        sleep_seconds = 1U;
      }
      else
      {
        sleep_seconds = report_period_s - (elapsed_ms / 1000U);
      }
      RPD_DEBUG_PRINTF("[SYS] cycle %u ms, sleep %u s\r\n",
                       (unsigned)elapsed_ms, (unsigned)sleep_seconds);
      Enter_Stop_Mode(sleep_seconds);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** 低功耗时钟方案：系统时钟 4MHz(HSI16 开 4 分频直供)，PLL 关闭。
   * 有源相位几乎全是 HAL_Delay/外设等待/软件 I2C(墙钟固定、与主频无关)，
   * 不需要更高主频；4MHz 下内核动态电流、电压档与 Flash 等待都更低：
   *   - HSI 开 4 分频(RCC_HSI_DIV4)，SYSCLK 直接用 4MHz；PLL 保持关闭；
   *   - 电压档位取 Scale3(L0 在 <=4.2MHz 允许 Range3，内核 1.2V 最省)；
   *   - Flash 等待：Scale3 下 0WS 支持到 4.2MHz。
   * 注意：USART2(PCLK1)115200 在 4MHz 下 BRR=35、误差 -0.79%(在容限内，
   * 4G AT 交互可靠)；ADC 分频取 PCLK/1 让 ADC 时钟维持 4MHz(>3.5MHz 免开
   * LFM)；软件 I2C 的 DelayUs 系数已按 4MHz 标定(见 virtual_iic.c)——
   * 改动主频必须同步复核这三处。 */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV4;         /* HSI16 开 4 分频 = 4MHz */
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_OFF;      /* 关闭 PLL，直接用 4MHz */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;   /* HSI(已 /4) = 4MHz */
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_RTC;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
