# 三路 PT100 温度采集 + 4G 上报（STM32L051C8T6）

电池供电的三路 PT100 温度变送器：三片 JHM1203（各自一组软件 I2C）采温，
经 4G 模块（FS-LCore-M307CL / ML307 系列 AT 指令集）以 Modbus 风格数据帧
上报到 `rpd-iot.com:6098`，其余时间 MCU 进 STOP、传感器与 4G 全部断电。

- MCU：STM32L051C8T6（64KB Flash / 8KB RAM），系统时钟 **4MHz**（HSI16÷4，PLL 关闭，电压档 Scale3）
- 当前占用：Code ≈ 26.8KB，RAM（ZI+RW）≈ 3.7KB（调试打开时）
- 编译：Keil MDK-ARM V5（ARMCC V5.06），工程 `MDK-ARM/STM32L0-PT100-3LU-4G.uvprojx`

---

## 1. 硬件引脚（对应 `3路温度-Sheet1.pdf`）

| 引脚 | 网络名 | 用途 |
|---|---|---|
| PC13 | KEY1 | 按键，按下为低（内部上拉）。上电 3s 内按住进标定模式 |
| PA2 / PA3 | USART2-TX / RX | 4G 模块串口（经 Q7/Q6 电平转换），115200 8N1 |
| PA11 | LED1 | 高电平点亮，上报期间常亮 |
| PA12 | ON/OFF-1203 | **IO 直接给三片 JHM1203 供电**（经 R24 0R），高=供电 |
| PB0 | ADC-IN8 | 电池电压检测，R11/R13 = 10k/10k 二分压 |
| PB1 | ON/OFF-VBAT | 高=接通电池分压支路（Q5→Q4），测完立刻关断 |
| PB2 | ON/OFF-4G | 高=给 4G 模块供电（Q3→Q2） |
| PB8 | WAKEUP | → 4G 模块 D/P。**R5 原理图标注 NC（未贴），本板该通路断开** |
| PB6 / PB7 | I2C1-SCL / SDA | JHM1203 #1（U5，接口 CN2） |
| PB10 / PB11 | I2C2-SCL / SDA | JHM1203 #2（U7，接口 CN4） |
| PB13 / PB12 | I2C3-SCL / SDA | JHM1203 #3（U8，接口 CN6） |
| PC14 / PC15 | OSC32 | LSE 32.768kHz，RTC 唤醒定时器时钟源 |
| PA13 / PA14 | SWDIO / SWCLK | 调试口，保留默认状态 |
| PA0 / PA1 | ADC-IN0 / IN1 | 原理图上只标了网络名、未接器件，**按未使用处理**（模拟输入） |

三片 JHM1203 共用同一从机地址 `0xF0`，但各自独占一组软件 I2C 总线，互不干扰。
未使用引脚在 `MX_GPIO_Init()` 里统一配成模拟输入，消除 STOP 下的穿透漏电。

### 关于 R5（重要）

PB8 → 模块 D/P 之间的 R5 未贴，**靠 D/P 让模块保持注网、进慢时钟睡眠的路线在本板上不可用**。
因此固件采用「每轮给 4G 模块上电 → 等注网 → 上报 → 断电」的省电路线：

- `at_analysis.h` 的 `RPD_4G_SLEEP_ENABLE = 0`
- `main.h` 的 `RPD_4G_DP_FITTED = 0`

若现场补焊 R5，把这两个宏一并置 1 即可切换到「常供电 + D/P 休眠」路线
（省掉每轮 15~40s 的注网时间，代价是待机电流略高）。极性若不对，把
`POWER_4G_DP_SLEEP_LEVEL` / `POWER_4G_DP_WAKE_LEVEL` 两个宏对调。

---

## 2. 目录结构

```
Core/Inc, Core/Src   CubeMX 外设层：gpio / adc / dma / usart / rtc / it / hal_msp
                     + main.c（主流程、时钟、STOP 休眠）
                     + bat_voltage.c（电池电压采样）
                     + debug_cfg.h（调试开关）
PT100/               JHM1203.h / JHM1203_as_ADC.c  三通道温度驱动（非阻塞状态机）
                     virtual_iic.c/h               GPIO 位带模拟 I2C
4G/                  at_analysis.c/h  AT 交互、上行帧、下行接收窗、Modbus 从机
                     ringbuffer.c/h   串口接收环形缓冲
                     report_cfg.c/h   上报周期存 EEPROM
debug/RTT/           SEGGER RTT（调试输出）
debug/src/           EasyLogger —— 保留备用，未加入编译（8KB RAM 放不下它的缓冲）
MDK-ARM/             Keil 工程
```

---

## 3. 一轮工作流程

```
上电
 ├─ 3s 内按住 KEY1 → 标定模式（三片 1203 常供电、三组 I2C 让出为高阻，LED 常亮）
 ├─ 读 EEPROM 上报周期（无记录用默认 300s），回填 Modbus 0x000A
 └─ 进入主循环，前 10 分钟为「上电配置阶段」：不休眠、连续上报保持在线，
    等平台下发上报周期；收到即提前结束

每轮：
 1) Modem_PowerOn()   建 USART2 → PB2 上电，模块在后台 boot + 注网
 2) Sensor_ReadAll()  1203 上电 → 三路总线恢复 → 三路并发采集 → 释放 I2C → 断电
 3) Battery_ReadOnce() PB1 通 → ADC 采 16 次取平均 → PB1 断
 4) wait_4g_network()  等 AT 应答 + CEREG 注册（最长 60s）
    send_4g_module()   AT → MIPOPEN → IMEI/ICCID/CSQ → 心跳 → 数据帧 → 下行接收窗 → MIPCLOSE
 5) 处理平台下发的新上报周期（校验 → 生效 → 存 EEPROM）
 6) Modem_PowerOff()  先 DeInit 串口释放 PA2/PA3，再断 PB2（避免 TX 高电平倒灌）
 7) Enter_Stop_Mode(周期 − 本轮有源耗时)，RTC 唤醒定时器定时唤醒
```

三路温度是**并发**采集的：三个状态机轮流推进，三片芯片的测量时间彼此重叠，
总耗时 ≈ 单路耗时（约 0.2~0.6s），而不是三倍。

**采集失败不沿用旧值**：某路未接传感器或 I2C 失败时，该路上报 `0x8000`
（`TEMP_INVALID_VALUE`，即 −3276.8℃，落在任何真实量程外），平台据此判该路无效。

---

## 4. 上行数据帧

`AT+MIPSEND=0,19` 提示符模式，等到 `>` 后发 19 字节裸数据：

| 偏移 | 长度 | 内容 |
|---|---|---|
| 0 | 1 | 设备地址 `0x01` |
| 1 | 1 | 功能码 `0x03` |
| 2 | 1 | 载荷长度 `0x0C`（12 字节） |
| 3 | 2 | 温度1（0.1℃，有符号，高字节在前） |
| 5 | 2 | 温度2（0.1℃） |
| 7 | 2 | 温度3（0.1℃） |
| 9 | 2 | 电池电压（**0.01V，厘伏 cV**，如 365 = 3.65V） |
| 11 | 2 | 上报次数（上电清零，自增） |
| 13 | 2 | 信号质量 CSQ |
| 15 | 2 | CRC16（Modbus 多项式 0xA001，**高字节在前**） |
| 17 | 2 | `\r\n` |

上报前还会发一帧心跳：`#<IMEI 15位>,<ICCID 20位>**`。

## 5. 下行（Modbus RTU 从机）

每轮上报后、关连接前开一个接收窗（配置阶段 60s，稳态平台静默 5s 即提前关窗）。
支持功能码 `0x03` 读、`0x10` 写，CRC 校验通过后原路 TCP 应答。

| 寄存器 | 读写 | 内容 |
|---|---|---|
| 0x0000 | R | 温度1（0.1℃） |
| 0x0001 | R | 温度2（0.1℃） |
| 0x0002 | R | 温度3（0.1℃） |
| 0x0003 | R | 电池电压（0.01V） |
| 0x0004 | R | 上报次数 |
| 0x0005 | R | 信号 CSQ |
| 0x0006–0x0015 | R/W | 配置寄存器窗口 |
| **0x000A** | R/W | **上报周期（秒）**，写入即生效并存 EEPROM |

改遥测寄存器个数时必须同步改 `MODBUS_CFG_REG_BASE`（两区必须连续）。
上报周期下限 `REPORT_PERIOD_MIN_S = 60s`：本板每轮都要冷启动注网，
一轮有源耗时 30~90s，小于它只会退化成连续上报、白耗电池。

---

## 6. 常用可调参数

| 参数 | 文件 | 默认 | 说明 |
|---|---|---|---|
| `REPORT_PERIOD_SECONDS` | `Core/Src/main.c` | 300 | 默认上报周期（秒），EEPROM 无记录时使用 |
| `BOOT_CFG_DURATION_MS` | `Core/Src/main.c` | 600000 | 上电配置阶段时长（10 分钟） |
| `MODULE_BOOT_TIMEOUT_MS` | `Core/Src/main.c` | 60000 | 4G 冷启动 + 注网等待上限 |
| `TEMPRETURE_L` / `_H` | `Core/Inc/main.h` | −50 / 200 | PT100 量程端点（℃），须与硬件电桥一致 |
| `TEMPRETURE_ADJ` | `Core/Inc/main.h` | 0 | 整机温度修正（℃），三路共用 |
| `BAT_LOW_VOLTAGE` | `Core/Inc/main.h` | 300 | 低压提示阈值（0.01V） |
| `RPD_DEBUG_ENABLE` | `Core/Inc/debug_cfg.h` | 1 | RTT 调试输出总开关，**量产请置 0** |
| `RPD_DEBUG_VERBOSE` | `Core/Inc/debug_cfg.h` | 0 | 1 = 打开每轮流水日志 |
| `RPD_4G_RECV_WINDOW_MS` | `4G/at_analysis.h` | 60000 | 下行接收窗上限 |
| `RPD_4G_RECV_IDLE_MS` | `4G/at_analysis.h` | 5000 | 稳态接收窗静默提前退出时间 |
| `CONNECT_CLOUD_PLATFORM` | `4G/at_analysis.c` | rpd-iot.com:6098 | 云平台地址 |

---

## 7. 编译、烧录、调试

```bash
# 命令行构建（Keil MDK 已安装）
"C:/Keil_v5/UV4/UV4.exe" -j0 -b MDK-ARM/STM32L0-PT100-3LU-4G.uvprojx -o build.log
# 产物：MDK-ARM/STM32L0-PT100-3LU-4G/STM32L0-PT100-3LU-4G.hex
```

调试输出走 SEGGER RTT（J-Link RTT Viewer 连上即可看），不占用串口。
`RPD_DEBUG_ENABLE=0` 时所有日志宏编译为空，无任何运行开销。

关键日志前缀：`[SYS]` 主流程 / `[PT100]` 三路采集 / `[BAT]` 电池 /
`[4G]` AT 交互 / `[JHM1..3]` 单路 I2C / `[MB]` Modbus 下行 / `[CFG]` 上报周期。

---

## 8. 注意事项

- **本工程已脱离 CubeMX 手工维护**（`.ioc` 仍是初始的空配置，未同步）。
  不要用 CubeMX 重新生成代码：会覆盖 `SystemClock_Config()`（4MHz + Scale3 的低功耗
  配置会被改回 32MHz PLL）、并删掉 ADC/USART2/DMA/RTC 的初始化调用。
  若确需回到 CubeMX 流程，需在其中补配：ADC1-IN8(PB0)、USART2(PA2/PA3)+DMA1_CH5、
  DMA1_CH1(ADC)、RTC(LSE)、以及 GPIO 标签，并手工恢复时钟配置。
- **改主频必须同步复核三处**：`virtual_iic.c` 的 `DelayUs` 系数（软件 I2C 会超速失效）、
  USART2 波特率误差、`adc.c` 的 ADC 分频。
- 电池电压单位是 **0.01V（厘伏）不是 mV**，`get_bat_voltage()` 按 VDD=2.5V
  （U2 = XC6206P252MR）与 1/2 分压换算，满量程 5.00V。
- 断任何一路电源前都要先释放对应引脚为模拟输入（`JH_deinit()` / `HAL_UART_DeInit()`），
  否则引脚高电平会经已断电器件的钳位二极管倒灌供电。
