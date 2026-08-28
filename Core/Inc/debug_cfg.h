#ifndef DEBUG_CFG_H
#define DEBUG_CFG_H

#include <stdint.h>

/* 调试总开关：0 = 关(量产/低功耗)，1 = 开(经 SEGGER RTT 输出)。
 * 关闭时所有 RPD_DEBUG_xxx 宏编译为空，RTT 相关代码不产生调用，
 * debug/RTT 里的两个 .c 仍可留在工程中(无调用即无开销)。 */
#define RPD_DEBUG_ENABLE 0

/* 冗余调试信息开关(仅在 RPD_DEBUG_ENABLE=1 时有意义)：
 *   0 = 精简(默认)：只保留下行接收窗口相关打印(URC、下行 hex、Modbus 解析
 *       与应答)以及各类错误提示；每轮流水日志(AT step ok、三路采集过程、
 *       发送帧 hex、电池电压等)全部静音。
 *   1 = 全量：恢复所有调试打印，排查上报链路问题时再打开。 */
#define RPD_DEBUG_VERBOSE 0

#if RPD_DEBUG_ENABLE
#include "SEGGER_RTT.h"
/* 直接用 RTT，不经 EasyLogger：本工程只需要一路裸文本输出，
 * L051C8 的 8KB RAM 也吃不下 elog 的 1KB 行缓冲 + 异步缓冲。
 * debug/src 下的 elog 代码保留备用，但不加入编译。 */
#define RPD_DEBUG_INIT() do { \
            SEGGER_RTT_Init(); \
            SEGGER_RTT_SetFlagsUpBuffer(0, SEGGER_RTT_MODE_NO_BLOCK_SKIP); \
        } while (0)
#define RPD_DEBUG_PRINTF(...) SEGGER_RTT_printf(0, __VA_ARGS__)
#define RPD_DEBUG_WRITE(buf, len) SEGGER_RTT_Write(0, (uint8_t *)(buf), (len))
#else
#define RPD_DEBUG_INIT() ((void)0)
#define RPD_DEBUG_PRINTF(...) ((void)0)
#define RPD_DEBUG_WRITE(buf, len) ((void)0)
#endif

/* 流水级(verbose)打印：RPD_DEBUG_VERBOSE=0 时编译为空 */
#if RPD_DEBUG_ENABLE && RPD_DEBUG_VERBOSE
#define RPD_DEBUG_VPRINTF(...) RPD_DEBUG_PRINTF(__VA_ARGS__)
#else
#define RPD_DEBUG_VPRINTF(...) ((void)0)
#endif

#endif /* DEBUG_CFG_H */
