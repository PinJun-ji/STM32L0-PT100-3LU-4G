//JHM1203 driver(Used as ADC) —— 三路 PT100 版
#include "main.h"            /* STM32L0 HAL */
#include "virtual_iic.h"
#include "JHM1203.h"
#include "debug_cfg.h"       /* RTT 调试输出，开关见 debug_cfg.h */

#define SLAVE_ADDR 0xF0       //I2C从器件的地址，8位地址，读写位固定为0，三片芯片共用

//============================================================
//数据类型定义
typedef struct _Sensor{
    uint8_t             IIC_DevAddress;     // I2C Device Address
    VIIC_Port           *VI2C;
}Sensor_t;
//============================================================

//============================================================
//定义变量：每路一份端口描述与器件描述
static VIIC_Port vi2c[JHM_CH_NUM];
static Sensor_t  jhm_chip[JHM_CH_NUM];

/* 三路软件 I2C 的引脚分配，与原理图一一对应：
 *   ch0 -> U5 (CN2)：SCL=PB6  SDA=PB7
 *   ch1 -> U7 (CN4)：SCL=PB10 SDA=PB11
 *   ch2 -> U8 (CN6)：SCL=PB13 SDA=PB12
 * 三片同址(0xF0)但各自独立总线，故不会相互应答。 */
static const struct {
    GPIO_TypeDef *port;
    uint16_t      scl_pin;
    uint16_t      sda_pin;
} jhm_pinmap[JHM_CH_NUM] = {
    { GPIOB, GPIO_PIN_6,  GPIO_PIN_7  },
    { GPIOB, GPIO_PIN_10, GPIO_PIN_11 },
    { GPIOB, GPIO_PIN_13, GPIO_PIN_12 },
};
//============================================================

//============================================================
//初始化三路I2C接口和从机地址
//返回值：空
void JH_init(void)
{
    uint8_t ch;

    // 三路 I2C 全在 GPIOB 上，确保时钟已使能
    __HAL_RCC_GPIOB_CLK_ENABLE();

    for (ch = 0; ch < JHM_CH_NUM; ch++)
    {
        vi2c[ch].SCL_Port = jhm_pinmap[ch].port;
        vi2c[ch].SDA_Port = jhm_pinmap[ch].port;
        vi2c[ch].SCL_Pin  = jhm_pinmap[ch].scl_pin;
        vi2c[ch].SDA_Pin  = jhm_pinmap[ch].sda_pin;

        jhm_chip[ch].VI2C           = &vi2c[ch];
        jhm_chip[ch].IIC_DevAddress = SLAVE_ADDR;

        Virtual_I2C_Init(jhm_chip[ch].VI2C);
    }

    DelayUs(1000); //等待器件上电完成，增加延时确保稳定
}

//断电前把三路 I2C 引脚释放为模拟输入，消除对已断电芯片的倒灌供电
void JH_deinit(void)
{
    uint8_t ch;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    for (ch = 0; ch < JHM_CH_NUM; ch++)
    {
        /* HAL_GPIO_DeInit 把 MODER 复位为模拟模式并清掉上拉，比
         * Virtual_I2C_DeInit 的数字输入更彻底(数字输入仍有穿透电流)。 */
        HAL_GPIO_DeInit(jhm_pinmap[ch].port,
                        jhm_pinmap[ch].scl_pin | jhm_pinmap[ch].sda_pin);
    }
}

//单路总线恢复：9 个 SCL 脉冲把从机从半吊子传输里踢出来，再补一个 STOP
void JH_bus_recover(uint8_t ch)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_TypeDef *port;
    uint16_t scl, sda;
    uint8_t i;

    if (ch >= JHM_CH_NUM)
    {
        return;
    }
    port = jhm_pinmap[ch].port;
    scl  = jhm_pinmap[ch].scl_pin;
    sda  = jhm_pinmap[ch].sda_pin;

    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin   = scl | sda;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &GPIO_InitStruct);
    HAL_GPIO_WritePin(port, scl | sda, GPIO_PIN_SET);

    for (i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET);
        DelayUs(50);
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
        DelayUs(50);
    }

    /* STOP：SCL 高时 SDA 由低变高 */
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET);
    DelayUs(50);
    HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
    DelayUs(50);
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
    DelayUs(50);
}
//============================================================

//============================================================
// 非阻塞温度采集状态机（每通道一份实例）
//
// 触发一次“电桥+温度”测量(CMD_GET_B_T)后，芯片需要数十~数百毫秒完成。
// 阻塞实现会把三路串起来等(最坏 3×600ms)；这里把流程拆成
// IDLE→WAIT_READY→READ 三步，由外层轮流推进三个通道，三片芯片的测量
// 时间彼此重叠，总耗时≈单路耗时。
//
// 用法：JHM_start(ch) 发起测量；循环调用 JHM_process(ch, &t) 推进，
//       返回 JHM_DONE 时 t 即该路温度(0.1℃)。JHM_read_all() 是把三路
//       并发跑完的现成封装。
//============================================================
#define CMD_GET_B_T         0xAC        // 触发电桥+温度测量，返回校准值
#define JHM120X_BUSY_BIT    (0x01 << 5) // 状态字忙标志位

#define JHM_MEAS_DELAY_MS   5U          // 触发后到首次读忙位的等待
#define JHM_POLL_PERIOD_MS  1U          // 轮询忙位的最小间隔
#define JHM_TIMEOUT_MS      600U        // 单路整体超时

typedef enum {
    JHM_ST_IDLE = 0,    // 空闲，等待 JHM_start 触发
    JHM_ST_WAIT_READY,  // 已触发，等待芯片测量完成(忙位清零)
    JHM_ST_READ         // 芯片就绪，读取并换算结果
} jhm_state_t;

static jhm_state_t s_state[JHM_CH_NUM]    = {JHM_ST_IDLE};
static uint8_t     s_pending[JHM_CH_NUM]  = {0};    // 有一次采集请求待处理
static uint32_t    s_start_tick[JHM_CH_NUM];        // 触发时刻
static uint32_t    s_poll_tick[JHM_CH_NUM];         // 上次读忙位时刻

// 把 6 字节结果中的 24 位电桥校准值线性映射为温度(0.1℃)
static int16_t jhm_bridge_to_decic(const unsigned char *R_data)
{
    unsigned int bridge_raw;
    double bridge, tempreture;

    bridge_raw  = (unsigned int)R_data[1] * 65536U;
    bridge_raw += (unsigned int)R_data[2] * 256U;
    bridge_raw += R_data[3];
    bridge = (double)bridge_raw / 16777216.0;   // 2^24
    tempreture = (bridge - 0.1) * (TEMPRETURE_H - TEMPRETURE_L) / 0.8 + TEMPRETURE_L;
    return (int16_t)(tempreture * 10.0);
}

// 请求开始一次测量；若上一次尚未结束，则在其完成后才会受理。
void JHM_start(uint8_t ch)
{
    if (ch >= JHM_CH_NUM)
    {
        return;
    }
    s_pending[ch] = 1;
}

// 推进指定通道的状态机。
// 返回 JHM_BUSY ：进行中/空闲，无新结果；
//      JHM_DONE ：本次测量完成，*temp_decic 有效；
//      JHM_ERROR：本次测量失败(I2C 错误或超时)。
JHM_Status JHM_process(uint8_t ch, int16_t *temp_decic)
{
    unsigned char cmd;
    unsigned char status = 0;
    unsigned char R_data[6] = {0};

    if (ch >= JHM_CH_NUM)
    {
        return JHM_ERROR;
    }

    switch (s_state[ch])
    {
    case JHM_ST_IDLE:
        if (!s_pending[ch])
            return JHM_BUSY;
        s_pending[ch] = 0;

        cmd = CMD_GET_B_T;
        if (Virtual_I2C_Master_Transmit(jhm_chip[ch].VI2C, jhm_chip[ch].IIC_DevAddress, &cmd, 1) != 0)
        {
            RPD_DEBUG_PRINTF("[JHM%u] trigger i2c fail\r\n", ch + 1);
            return JHM_ERROR;          // 触发失败，保持 IDLE，下次重新发起
        }

        s_start_tick[ch] = HAL_GetTick();
        s_poll_tick[ch]  = s_start_tick[ch];
        s_state[ch]      = JHM_ST_WAIT_READY;
        return JHM_BUSY;

    case JHM_ST_WAIT_READY:
        // 触发后先等固定测量时间
        if ((HAL_GetTick() - s_start_tick[ch]) < JHM_MEAS_DELAY_MS)
            return JHM_BUSY;
        // 其后每 ~1ms 读一次忙位
        if ((HAL_GetTick() - s_poll_tick[ch]) < JHM_POLL_PERIOD_MS)
            return JHM_BUSY;
        s_poll_tick[ch] = HAL_GetTick();

        if (Virtual_I2C_Master_Receive(jhm_chip[ch].VI2C, jhm_chip[ch].IIC_DevAddress, &status, 1) != 0)
        {
            RPD_DEBUG_PRINTF("[JHM%u] status read i2c fail\r\n", ch + 1);
            s_state[ch] = JHM_ST_IDLE;
            return JHM_ERROR;
        }
        if (status & JHM120X_BUSY_BIT)
        {
            if ((HAL_GetTick() - s_start_tick[ch]) > JHM_TIMEOUT_MS)
            {
                RPD_DEBUG_PRINTF("[JHM%u] busy timeout (%dms)\r\n", ch + 1, (int)JHM_TIMEOUT_MS);
                s_state[ch] = JHM_ST_IDLE;
                return JHM_ERROR;      // 超时
            }
            return JHM_BUSY;           // 仍忙，继续等
        }
        s_state[ch] = JHM_ST_READ;
        return JHM_BUSY;

    case JHM_ST_READ:
        s_state[ch] = JHM_ST_IDLE;
        if (Virtual_I2C_Master_Receive(jhm_chip[ch].VI2C, jhm_chip[ch].IIC_DevAddress, R_data, 6) != 0)
        {
            RPD_DEBUG_PRINTF("[JHM%u] read data i2c fail\r\n", ch + 1);
            return JHM_ERROR;
        }
        if (temp_decic != 0)
            *temp_decic = jhm_bridge_to_decic(R_data);
        return JHM_DONE;

    default:
        s_state[ch] = JHM_ST_IDLE;
        return JHM_BUSY;
    }
}

// 三路并发采集一次，全部结束或超时后返回成功路数。
uint8_t JHM_read_all(int16_t *temp_decic, uint8_t *valid, uint32_t timeout_ms)
{
    uint8_t  ch;
    uint8_t  done_mask = 0;         // bit ch: 该路已出结果(成功或失败)
    uint8_t  ok_cnt = 0;
    uint32_t t0;
    int16_t  t = 0;
    JHM_Status st;

    for (ch = 0; ch < JHM_CH_NUM; ch++)
    {
        if (valid != 0)
        {
            valid[ch] = 0;
        }
        JHM_start(ch);
    }

    t0 = HAL_GetTick();
    while (done_mask != ((1U << JHM_CH_NUM) - 1U))
    {
        for (ch = 0; ch < JHM_CH_NUM; ch++)
        {
            if (done_mask & (1U << ch))
                continue;

            st = JHM_process(ch, &t);
            if (st == JHM_DONE)
            {
                if (temp_decic != 0)
                {
                    temp_decic[ch] = t;
                }
                if (valid != 0)
                {
                    valid[ch] = 1;
                }
                ok_cnt++;
                done_mask |= (uint8_t)(1U << ch);
            }
            else if (st == JHM_ERROR)
            {
                RPD_DEBUG_PRINTF("[JHM%u] measure failed\r\n", ch + 1);
                done_mask |= (uint8_t)(1U << ch);
            }
        }

        /* 外层兜底超时：单路状态机自带 600ms 忙超时，这里再防"触发失败后
         * 一直停在 IDLE"之类的死等。超时未出结果的通道保持 valid=0。 */
        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            for (ch = 0; ch < JHM_CH_NUM; ch++)
            {
                if (!(done_mask & (1U << ch)))
                {
                    RPD_DEBUG_PRINTF("[JHM%u] read_all timeout\r\n", ch + 1);
                    s_state[ch]   = JHM_ST_IDLE;
                    s_pending[ch] = 0;
                }
            }
            break;
        }
    }

    RPD_DEBUG_VPRINTF("[JHM] read_all: %u/%u ok, %ums\r\n",
                      ok_cnt, (unsigned)JHM_CH_NUM, (unsigned)(HAL_GetTick() - t0));
    return ok_cnt;
}
//============================================================
