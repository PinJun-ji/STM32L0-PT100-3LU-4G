#ifndef __REPORT_CFG_H__
#define __REPORT_CFG_H__

#include <stdint.h>

/* 平台可下发的上报周期(秒)合法范围。
 * 上限即 RTC WUT (CK_SPRE_16BITS) 上限 65535s(约 18.2h)，寄存器本身 16 位保证；
 * 下限防平台误写过小值：本板 4G 模块每轮都要冷启动注网，一轮有源耗时约
 * 30~90s(注网 + 三路采集 + 上报 + 接收窗)，小于它只会退化成"连续上报"、
 * 白耗电池，故 60s 以下直接拒收。 */
#define REPORT_PERIOD_MIN_S     60U

/* 从 EEPROM 读取平台下发过的上报周期(秒)。
 * 返回 0 表示 EEPROM 无有效记录(从未下发过/校验失败)，调用方用默认周期。 */
uint16_t report_period_load(void);

/* 把上报周期(秒)写入 EEPROM(断电保存)。与现存值相同则跳过写入。
 * 返回 1=成功(或无需写)，0=EEPROM 编程失败。 */
uint8_t report_period_save(uint16_t seconds);

#endif  /* __REPORT_CFG_H__ */
