#ifndef __AT_ANALYSIS_H__
#define __AT_ANALYSIS_H__

#include <stdint.h>

/* ===================== 4G 功能配置开关 ===================== */

/* 4G 模块 D/P 慢时钟睡眠开关：
 *   1 = 开：开机注网后发 AT 使能慢时钟睡眠，空闲期拉 D/P 让模块休眠(保持注网)；
 *   0 = 关(本板默认)：不发睡眠命令，空闲期直接由 POWER_4G(PB2) 给模块断电。
 * 本板 PB8->模块 D/P 之间的 R5 在原理图上标注 NC(未贴)，该通路默认断开，
 * 拉 D/P 无效，因此这里必须保持 0，靠"每轮上电->注网->上报->断电"省电。
 * 若现场补焊 R5，可把本开关与 main.h 的 RPD_4G_DP_FITTED 一并置 1，
 * 换成"常供电 + D/P 休眠"路线(省去每轮注网时间，但待机电流略高)。 */
#define RPD_4G_SLEEP_ENABLE     1

/* 4G 下行接收开关：
 *   1 = 开：每轮上报后、关 TCP 前都开 RPD_4G_RECV_WINDOW_MS 接收窗等平台下行，
 *       收到交给 cloud_data_handler() 处理(如改上报周期)——每轮都开=配置成功率最高；
 *   0 = 关：发完立即关连接、不等下行(省电但平台无法下发配置)。 */
#define RPD_4G_RECV_ENABLE      1

/* 每轮上报后等待云平台下行的窗口时长(ms)。窗口内没等到 URC 就关连接；
 * 收到上报周期(写 0x000A)即提前结束。窗口越长、越常开，配置成功率越高但越费电。 */
#define RPD_4G_RECV_WINDOW_MS   60000U

/* 稳态(非上电配置阶段)接收窗的"静默提前退出"超时(ms)：发送完毕后，若平台在此
 * 时间内无任何下行，即判定本轮无配置、提前关窗，避免 60s 窗把上报周期顶到 60s。
 * 平台一旦开始下发，每收一帧就重新给这段静默预算续期，直到平台静默满此值或到达
 * RPD_4G_RECV_WINDOW_MS 上限——既不丢配置，又能把周期压到设定值。
 * 上电配置阶段仍用满 RPD_4G_RECV_WINDOW_MS，不受此限，保配置成功率。
 * 若平台下发配置的响应偏慢导致偶尔丢配置，可适当调大此值。 */
#define RPD_4G_RECV_IDLE_MS     5000U

/* 单次下行数据的最大接收字节数(超出部分截断) */
#define RPD_4G_RECV_MAX_LEN     64U

/* =========================================================== */

/* ===================== Modbus 从机(下行指令)参数 ===================== */

/* 本机 Modbus 设备地址(上行数据帧与下行指令共用) */
#define MODBUS_DEV_ADDR         0x01

/* 平台可写(功能码 0x10)的配置寄存器窗口：起始地址与个数。
 * 平台实际把可配置数据点建在小地址区(实测下发过读 0x000A)，故窗口取
 * 0x0006~0x0015：紧跟只读遥测区(0x0000~0x0005)、与其连续，覆盖 0x000A；
 * 未写过的寄存器读为 0。若平台改用协议文档 8.2 示例的 0x1B00，改 BASE 即可。
 * 注意：范围校验假定本窗口与遥测区连续(BASE == MODBUS_TELE_REG_NUM)，
 * 改遥测寄存器个数时必须同步改 BASE。
 * 窗口外的写请求回异常码 0x02(非法地址)。 */
#define MODBUS_CFG_REG_BASE     0x0006U
#define MODBUS_CFG_REG_NUM      16U

/* 只读遥测寄存器个数(功能码 0x03，0x0000 起)：
 * 0x0000 温度1(0.1C) / 0x0001 温度2(0.1C) / 0x0002 温度3(0.1C)
 * / 0x0003 电池(0.01V,即厘伏cV) / 0x0004 上报次数 / 0x0005 信号 CSQ，
 * 与上行数据帧载荷顺序一致。
 * 某路 PT100 未接或采集失败时，对应寄存器与上行帧字段填
 * TEMP_INVALID_VALUE(0x8000)，平台据此判该路无效。 */
#define MODBUS_TELE_REG_NUM     6U

/* PT100 通道数(与 JHM1203.h 的 JHM_CH_NUM 一致) */
#define TEMP_CH_NUM             3U

/* 无效温度标记：该路未接传感器或本轮采集失败。取 int16 最小值 0x8000
 * (-3276.8℃)，落在任何真实量程之外，平台可据此区分"无效"与"0℃"。 */
#define TEMP_INVALID_VALUE      ((int16_t)0x8000)

/* 上报周期配置寄存器：平台数据点实测经 0x10 写 0x000A 下发，单位：秒。
 * 该地址必须落在配置寄存器窗口 [MODBUS_CFG_REG_BASE, +MODBUS_CFG_REG_NUM) 内。 */
#define MODBUS_REG_REPORT_PERIOD    0x000AU

/* 读取平台通过 0x10 写入的配置寄存器当前值。
 * reg_addr 取 [MODBUS_CFG_REG_BASE, MODBUS_CFG_REG_BASE+MODBUS_CFG_REG_NUM)，
 * 越界返回 0。应用层(如改上报周期)在每轮上报后轮询此接口即可。 */
uint16_t modbus_get_cfg_reg(uint16_t reg_addr);

/* 设备侧写配置寄存器缓存(越界忽略，不触发"平台下发周期"事件)。
 * 用途：上电把 EEPROM 恢复/默认的上报周期回填到 0x000A，
 * 否则寄存器缓存重上电清零，平台复读 0x000A 会得到 0、误判配置丢失。 */
void modbus_set_cfg_reg(uint16_t reg_addr, uint16_t value);

/* 取走"平台刚写入上报周期"事件(一次性，读走即清)：
 * 自上次调用以来平台经 0x10 写过 MODBUS_REG_REPORT_PERIOD，
 * 返回 1 并把秒数写入 *seconds；否则返回 0。
 * 每轮 send_4g_module() 之后由 main 调用，用于生效并存 EEPROM。 */
uint8_t modbus_take_period_update(uint16_t *seconds);

/* ==================================================================== */

void at_uart_init(void);
void uart_idle_init(void);
/* 上报一轮数据。
 * temp10       : 三路温度，单位 0.1℃，无效路填 TEMP_INVALID_VALUE；
 * bat_voltage  : 电池电压，单位 0.01V(厘伏 cV，非 mV)；
 * boot_cfg_phase: 1=上电配置阶段——接收窗用满 RPD_4G_RECV_WINDOW_MS 保配置成功率；
 *                 0=稳态——接收窗平台静默 RPD_4G_RECV_IDLE_MS 即提前退出，保上报周期精度。 */
void send_4g_module(const int16_t *temp10, uint16_t bat_voltage, uint8_t boot_cfg_phase);

/* 4G 模块冷启动后等待其可响应 AT 并完成网络注册(+CEREG stat=1/5)。
 * 本板每轮都给模块重新上电，上报前必须先等它就绪，否则 MIPOPEN 会因
 * 未注网连续失败。timeout_ms 为总预算(建议 30~60s，弱信号下注网较慢)。
 * 返回 1=已注网可建连，0=超时(调用方仍可尝试上报，失败会有明确日志)。 */
uint8_t wait_4g_network(uint32_t timeout_ms);

/* 使能 ML307 慢时钟睡眠(DTR/D-P 控制)。必须在注网完成后调用一次，
 * 否则仅靠拉 D/P 引脚电平，模块不会真正进入低功耗睡眠。
 * 仅在 RPD_4G_SLEEP_ENABLE=1 时由 main 调用。
 * 返回 1=模块应答 OK，0=失败(超时/ERROR)。 */
uint8_t enable_4g_sleep(void);

/* 云平台下行数据处理：按 Modbus RTU 从机协议解析(协议文档 8.1/8.2)。
 * 支持 0x03 读寄存器、0x10 写多寄存器，校验通过后原路 TCP 应答；
 * 平台写入的值缓存在配置寄存器窗口，用 modbus_get_cfg_reg() 读取。 */
void cloud_data_handler(uint8_t *data, uint16_t len);

#endif  /* __AT_ANALYSIS_H__ */
