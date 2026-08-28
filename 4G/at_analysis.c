#include "usart.h"
#include "at_analysis.h"
#include "ringbuffer.h"
#include "string.h"
#include "debug_cfg.h"

/* 失败即跳到 send_4g_module 尾部的 fail_cleanup：先关 socket 再退，
 * 并打印失败的具体步骤名，便于定位是哪条 AT 交互挂了。
 * 不关就退会留下残留连接(如 MIPOPEN 成功后 MCCID 失败)，把下一轮的
 * MIPOPEN 顶成 ERROR，形成连锁失败。
 * "step ok" 属每轮流水，走 VPRINTF(默认静音)；FAILED 是错误，始终打印。 */
#define CHECK_RETURN(step)          do\
                                    {\
                                        if (ret == 0)\
                                        {\
                                            RPD_DEBUG_PRINTF("[4G] step [%s] FAILED\r\n", step);\
                                            goto fail_cleanup;\
                                        }\
                                        RPD_DEBUG_VPRINTF("[4G] step [%s] ok\r\n", step);\
                                    } while (0)

#define CHECK_MODULE_ONLINE         "AT\r\n"
#define CONNECT_CLOUD_PLATFORM      "AT+MIPOPEN=0,\"TCP\",\"rpd-iot.com\",6098\r\n"
#define GET_CONNECT_STATE           "AT+MIPSTATE=0\r\n"
#define GET_CONNECT_STATE_COMP      "\"rpd-iot.com\",6098,\"CONNECTED\"\r\n"
#define GET_IMEI                    "AT+GSN=1\r\n"
#define GET_IMEI_HEAD               "\r\n+GSN: "
#define GET_ICCID                   "AT+MCCID\r\n"
#define GET_ICCID_HEAD              "\r\n+MCCID: "
#define GET_SIGNAL_QUALITY          "AT+CSQ\r\n"
#define GET_SIGNAL_QUALITY_HEAD     "\r\n+CSQ: "
#define AT_OK                       "\r\nOK\r\n"
#define AT_CME                      "\r\n+CME ERROR:"
/* 裸 ERROR 应答：CMEE=0 时的通用错误、以及 MIP 类命令语义失败(socket 已占用/
 * 未打开等)常回此格式。原先只识别 AT_CME，收到裸 ERROR 只能磨满超时再重试，
 * 白白空等数秒。前后 \r\n 定界，不会误匹配 "\r\n+CME ERROR:" 中的 "ERROR"。 */
#define AT_ERROR                    "\r\nERROR\r\n"

/* 单条 AT 命令的应答等待上限(ms，真实墙钟)。原实现用"循环计数 1000 + 每轮
 * HAL_Delay(1)"近似 1s，但 L0 的 HAL_Delay(1) 实为约 2ms(见 stm32l0xx_hal.c
 * 的 wait+=uwTickFreq)，实际约 2s——此处显式取 2000ms 保持与原墙钟一致、
 * 且用 HAL_GetTick() 差值判定，不再依赖循环次数。失败命令靠命中 ERROR/CME
 * 秒退，超时只对"模块完全无响应"生效。 */
#define AT_CMD_TIMEOUT_MS           2000U

/* ML307 低功耗(慢时钟睡眠)使能命令。
 * sleepmode=2 表示由 DTR(本工程的 D/P 脚) 控制睡眠：DTR 处于"允许睡眠"电平时
 * 模块进慢时钟，处于"唤醒"电平时退出。末尾 1 表示掉电保存到 NV，开机发一次即可。
 * 不发此命令，模块默认停在全功能待机(mA 级)，拉 D/P 引脚无效。
 * 若所用核心板固件对该命令回 ERROR，请对照其 AT 手册调整(部分固件写法为
 * AT+MLPMCFG="sleepmode",1 或不带 save 参数)。 */
#define ENABLE_SLEEP_MODE           "AT+MLPMCFG=\"sleepmode\",2,1\r\n"

/* ML307 TCP 下行接收：
 * 直吐模式(实测本工程模块固件即此模式)：URC 为
 *   +MIPURC: "rtcp",<id>,<len>,<原始数据>，数据直接跟在长度后；
 * 缓存模式：URC 为 +MIPURC: "recv",<id>,<len>，数据存在模块缓存里，
 *   需发 AT+MIPREAD=<id>,<len> 读取，应答 "+MIPREAD: <id>,<len>\r\n<原始数据>"。
 * 两种头等长(18 字节)，recv_4g_module() 先找 rtcp 再找 recv，均做兼容。 */
#define RECV_URC_HEAD               "+MIPURC: \"rtcp\",0,"
#define RECV_URC_HEAD_BUFFERED      "+MIPURC: \"recv\",0,"
#define READ_DATA_HEAD              "+MIPREAD: 0,"

static uint8_t recv_buf[256] = {0};
static ringbuf at_ringbuf = {0};
static uint8_t imei[16] = {0};
static uint8_t iccid[21] = {0};

/* ---- Modbus 从机寄存器 ----
 * 配置寄存器(可写,0x10)：MODBUS_CFG_REG_BASE 起 MODBUS_CFG_REG_NUM 个，
 *   平台下发后由 modbus_get_cfg_reg() 供应用层读取；
 * 遥测寄存器(只读,0x03)：0x0000~0x0002 三路温度 / 0x0003 电池
 *   / 0x0004 上报次数 / 0x0005 信号，每次 send_4g_module() 刷新缓存。 */
static uint16_t modbus_cfg_regs[MODBUS_CFG_REG_NUM] = {0};
static int16_t  last_temp10[TEMP_CH_NUM] = {TEMP_INVALID_VALUE,
                                            TEMP_INVALID_VALUE,
                                            TEMP_INVALID_VALUE};
static uint16_t last_bat = 0;
static uint16_t last_csq = 0;
static uint16_t send_times = 0;

/* "平台写入上报周期"一次性事件：0x10 写命中 MODBUS_REG_REPORT_PERIOD 时置位，
 * main 每轮上报后用 modbus_take_period_update() 取走(生效 + 存 EEPROM)。 */
static uint8_t  g_period_dirty = 0;
static uint16_t g_period_new = 0;

uint16_t crc_calculate(uint8_t *buf, int len)
{
	uint16_t crc = 0xFFFF;
	int pos = 0;
    int i = 0;
	for (pos = 0; pos < len; pos++)
	{
		crc ^= buf[pos];
		for (i = 8; i != 0; i--)
		{
			if ((crc & 0x0001) != 0)
			{
				crc >>= 1;
				crc ^= 0xA001;
			}
			else crc >>= 1;
		}
	}
	return crc;
}

/* 在 str 的前 max_len 个字节内按字节查找 substr(以 NUL 结尾的 C 字符串)。
 * 关键：搜索范围由 max_len(调用方传入的"已接收字节数")界定，而非 strlen(str)，
 * 因此 str 段允许含 0x00 —— 下行二进制载荷常见 0x00。原实现用 strlen 定界，
 * 遇 str 中第一个 0x00 即截止，会让其后到达的合法 URC 永久搜不到、整个接收窗
 * 报废。substr 为文本常量、不含内嵌 0x00，故用 memcmp 逐字节比对。
 * 所有调用点须传对应缓冲的有效字节数(index/idx)，不能再传子串长度或 sizeof。 */
static char *my_safe_strstr(const char *str, const char *substr, size_t max_len)
{
    size_t substr_len;
    size_t i;

    if (str == NULL || substr == NULL || max_len == 0) {
        return NULL;
    }

    substr_len = strlen(substr);
    if (substr_len == 0) {
        return (char *)str;
    }
    if (substr_len > max_len) {
        return NULL;
    }

    for (i = 0; i <= max_len - substr_len; i++) {
        if (memcmp(&str[i], substr, substr_len) == 0) {
            return (char *)(&str[i]);
        }
    }

    return NULL;
}

int string_to_num(const char *str)
{
    int result = 0;
    int digit_count = 0;
    
    if (str == NULL) {
        return 0;  // 无效输入
    }
    
    // 跳过前导空格
    while (*str == ' ') {
        str++;
    }
    
    // 解析数字，遇到非数字字符（如逗号、\r 等分隔符）即停止累加并返回当前结果。
    // 之前遇分隔符直接 return 0 会让 CSQ 单位数（"5," "9," 等）被误判为 0。
    while (*str != '\0' && *str != ' ') {
        if (*str >= '0' && *str <= '9') {
            if (digit_count >= 3) {
                break;  // 超过3位，保留已解析部分
            }
            result = result * 10 + (*str - '0');
            digit_count++;
            if (result > 999) {
                return 0;  // 真正越界才视为无效
            }
        } else {
            break;  // 遇到分隔符，正常结束
        }
        str++;
    }

    return result;
}

#if RPD_4G_RECV_ENABLE
/* 下行残留缓冲：
 *  (1) recv_4g_module 解析完一帧后，把帧尾之后的字节(同一突发里粘接的下一条 URC)
 *      存这里，下次调用先载入再解析，支持一次连接内平台连续下发的多帧下行；
 *  (2) AT 收包函数(wait_resp)在等命令应答时，若混进了平台下行 URC(接收窗开启前
 *      到达)，用 stash_downlink_urc() 救进这里，避免被当废字节丢弃。
 * 每轮进 send_4g_module 时 recv_reset_residual() 清空，不跨轮保留。 */
static uint8_t  s_dl_residual[256] = {0};
static uint16_t s_dl_residual_len = 0;

static void recv_reset_residual(void)
{
    s_dl_residual_len = 0;
}

/* 在 buf[0..len) 里找下行 URC(rtcp/recv 头)，命中则把从 URC 头到末尾的字节追加进
 * s_dl_residual，供随后的接收窗 recv_4g_module 解析。无 URC 则什么都不做(不影响
 * 正常命令应答)。 */
static void stash_downlink_urc(const char *buf, uint16_t len)
{
    const char *urc = my_safe_strstr(buf, RECV_URC_HEAD, len);
    uint16_t off = 0;
    uint16_t n = 0;

    if (urc == NULL)
    {
        urc = my_safe_strstr(buf, RECV_URC_HEAD_BUFFERED, len);
    }
    if (urc == NULL)
    {
        return;
    }
    off = (uint16_t)(urc - buf);
    n = (uint16_t)(len - off);
    if (n > (uint16_t)(sizeof(s_dl_residual) - s_dl_residual_len))
    {
        n = (uint16_t)(sizeof(s_dl_residual) - s_dl_residual_len);
    }
    if (n > 0)
    {
        memcpy(&s_dl_residual[s_dl_residual_len], &buf[off], n);
        s_dl_residual_len = (uint16_t)(s_dl_residual_len + n);
    }
}
#endif  /* RPD_4G_RECV_ENABLE */

/* 打印一段串口原始应答(可见字符直显、\r\n 折叠成 '|'、其余 [hex]) */
static void at_print_raw(const char *tag, const char *buf, uint16_t len)
{
    uint16_t i = 0;
    uint8_t c = 0;

    RPD_DEBUG_PRINTF("[4G] %s %u bytes: ", tag, len);
    for (i = 0; i < len; i++)
    {
        c = (uint8_t)buf[i];
        if (c >= 0x20 && c < 0x7F)
        {
            RPD_DEBUG_PRINTF("%c", c);
        }
        else if (c == '\n')
        {
            RPD_DEBUG_PRINTF("|");
        }
        else if (c != '\r')
        {
            RPD_DEBUG_PRINTF("[%02x]", c);
        }
    }
    RPD_DEBUG_PRINTF("\r\n");
}

/* AT 交互失败诊断：把最后一次尝试收到的原始字节打出来。
 * 空 dump = 模块根本没回(供电/睡眠/串口)；
 * 有 ERROR/+CME 码说明模块在线，对照 ML307 手册即知 SIM/注网/socket 原因。 */
static void at_dump_fail(const char *buf, uint16_t len)
{
    at_print_raw("fail rx", buf, len);
}

#if RPD_DEBUG_ENABLE
/* 失败轮网络状态速查：逐条发 SIM/信号/注网/PDP 查询，原样打印应答(带命令
 * 回显，自带标注)，不判结果、不重试，每条最多等 500ms。仅诊断用，挂在
 * send_4g_module 的 fail_cleanup，用于区分欠压掉 SIM / 无信号 / 未注网。 */
static void at_diag_net_status(void)
{
    static const char *cmds[] = {
        "AT+CPIN?\r\n",     /* SIM 就绪：READY 才正常 */
        "AT+CSQ\r\n",       /* 信号强度：99 = 无信号 */
        "AT+CEREG?\r\n",    /* 注网状态：,1 或 ,5 = 已注册 */
        "AT+CGATT?\r\n",    /* PS 附着：1 = 已附着(能开数据业务) */
    };
    char buf[128] = {0};
    uint16_t idx = 0;
    uint16_t elapsed = 0;
    uint16_t n = 0;
    uint16_t i = 0;
    uint8_t k = 0;
    uint8_t data = 0;

    for (k = 0; k < sizeof(cmds) / sizeof(cmds[0]); k++)
    {
        memset(buf, 0, sizeof(buf));
        idx = 0;
        elapsed = 0;
        HAL_UART_Transmit(&huart2, (uint8_t *)cmds[k], strlen(cmds[k]), 1000);
        while (elapsed < 500)
        {
            n = ringbuffer_space_len(&at_ringbuf);
            if (n == 0)
            {
                HAL_Delay(1);
                elapsed++;
                continue;
            }
            for (i = 0; i < n; i++)
            {
                ringbuffer_getchar(&at_ringbuf, &data);
                if (idx < sizeof(buf) - 1)
                {
                    buf[idx++] = (char)data;
                }
            }
            if (my_safe_strstr(buf, AT_OK, idx) ||
                my_safe_strstr(buf, "ERROR", idx))
            {
                break;
            }
            HAL_Delay(1);
            elapsed++;
        }
        at_print_raw("diag", buf, idx);
    }
}
#endif  /* RPD_DEBUG_ENABLE */

void at_uart_init()
{
    ringbuffer_init(&at_ringbuf, RINGBUF_SIZE);
}

void uart_idle_init()
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, recv_buf, sizeof(recv_buf));
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint16_t i = 0;

    for (i = 0; i < Size; i++)
    {
        if (ringbuffer_get_state(&at_ringbuf) != RINGBUFFER_FULL)
        {
            ringbuffer_putchar(&at_ringbuf, recv_buf[i]);
        }
    }

    /* 在此统一重挂 IDLE-DMA 接收。DMA 为 NORMAL 模式：
     *   - IDLE / TC 事件：HAL 已把 RxState 置回 READY 并停止接收，必须重挂，
     *     否则收满 256B(TC) 或一次 IDLE 后接收链路永久停摆——TC 走 DMA 中断、
     *     不经过 USART2_IRQHandler，是原先"无空闲长突发打死串口"的根因；
     *   - HT(半传输)事件：RxState 仍为 BUSY_RX，DMA 继续传，不能重挂。
     * 用 RxState 判定即可精确区分这三种事件，只在接收已停时重挂。 */
    if (huart->RxState == HAL_UART_STATE_READY)
    {
        uart_idle_init();
    }
}

static uint8_t at_cmd_send(const char *cmd, const char *recv_compare_cmd)
{
    char cmd_recv_buf[256] = {0};
    uint16_t cmd_recv_buf_index = 0;
    uint8_t data = 0;
    uint16_t ringbuf_data_len = 0;
    uint16_t i = 0;
    uint8_t cmd_len = strlen(cmd);
    uint8_t retry_times = 0;
    uint32_t start_tick = 0;

retry:
    /* 重发前排空接收缓冲：清掉上一条命令命中后残留的尾部(如 MIPSTATE 命中
     * CONNECTED 后跟随的 OK)、以及上一次尝试的迟到应答，避免这些残留被当成
     * 本次命令的应答而误判成功/失败。 */
    while (ringbuffer_space_len(&at_ringbuf) > 0)
    {
        ringbuffer_getchar(&at_ringbuf, &data);
    }
    memset(cmd_recv_buf, 0, sizeof(cmd_recv_buf));
    cmd_recv_buf_index = 0;
    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, cmd_len, 1000);

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < AT_CMD_TIMEOUT_MS)
    {
        ringbuf_data_len = ringbuffer_space_len(&at_ringbuf);
        if (ringbuf_data_len == 0)
        {
            HAL_Delay(1);
            continue;
        }
        for (i = 0; i < ringbuf_data_len; i++)
        {
            ringbuffer_getchar(&at_ringbuf, &data);
            /* 留 1 字节给末尾 '\0'，保证按 index 限长搜索时不越界 */
            if (cmd_recv_buf_index < sizeof(cmd_recv_buf) - 1)
            {
                cmd_recv_buf[cmd_recv_buf_index++] = (char)data;
            }
        }

        if (my_safe_strstr(cmd_recv_buf, recv_compare_cmd, cmd_recv_buf_index))
        {
            return 1;
        }

        /* 失败应答：+CME ERROR 用 AT_CME 头命中，裸 ERROR 用 AT_ERROR 命中。
         * 命中即判本命令失败，立即重试(<3 次)或返回 0，不再空等满超时。 */
        if (my_safe_strstr(cmd_recv_buf, AT_CME, cmd_recv_buf_index) ||
            my_safe_strstr(cmd_recv_buf, AT_ERROR, cmd_recv_buf_index))
        {
            if (++retry_times < 3)
                goto retry;
            at_dump_fail(cmd_recv_buf, cmd_recv_buf_index);
            return 0;
        }

        HAL_Delay(1);
    }

    if (++retry_times < 3)
        goto retry;
    at_dump_fail(cmd_recv_buf, cmd_recv_buf_index);
    return 0;
}

static uint8_t get_module_param(const char *cmd, const char *head_compare, uint8_t *get_data, uint8_t get_len)
{
    char cmd_recv_buf[256] = {0};
    uint16_t cmd_recv_buf_index = 0;
    uint8_t data = 0;
    uint16_t ringbuf_data_len = 0;
    uint16_t i = 0;
    uint8_t cmd_len = strlen(cmd);
    uint8_t head_compare_len = strlen(head_compare);
    char *get_data_addr = NULL;
    uint8_t retry_times = 0;
    uint32_t start_tick = 0;

retry:
    /* 重发前排空接收缓冲，清掉上一条命令的残留应答(同 at_cmd_send) */
    while (ringbuffer_space_len(&at_ringbuf) > 0)
    {
        ringbuffer_getchar(&at_ringbuf, &data);
    }
    memset(cmd_recv_buf, 0, sizeof(cmd_recv_buf));
    cmd_recv_buf_index = 0;
    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, cmd_len, 1000);

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < AT_CMD_TIMEOUT_MS)
    {
        ringbuf_data_len = ringbuffer_space_len(&at_ringbuf);
        if (ringbuf_data_len == 0)
        {
            HAL_Delay(1);
            continue;
        }
        for (i = 0; i < ringbuf_data_len; i++)
        {
            ringbuffer_getchar(&at_ringbuf, &data);
            if (cmd_recv_buf_index < sizeof(cmd_recv_buf) - 1)
            {
                cmd_recv_buf[cmd_recv_buf_index++] = (char)data;
            }
        }

        get_data_addr = my_safe_strstr(cmd_recv_buf, head_compare, cmd_recv_buf_index);
        if (get_data_addr)
        {
            get_data_addr += head_compare_len;
            /* 等 head 之后收齐 get_len 个非零字节(定长字段：IMEI 15 / ICCID 20 /
             * CSQ 2)。cmd_recv_buf 末字节恒为 0，充当哨兵，扫描不会越界。
             * 注意：get_len 为定长占位，若 ICCID 实际短于 20 位，末字节可能落在
             * '\r' 上被拷入——现网国内卡为 20 位，暂按定长处理。 */
            for (i = 0; i < get_len; i++)
            {
                if (!get_data_addr[i])
                    break;
            }
            if (i == get_len)
            {
                memcpy(get_data, get_data_addr, get_len);
                return 1;
            }
        }
        if (my_safe_strstr(cmd_recv_buf, AT_CME, cmd_recv_buf_index) ||
            my_safe_strstr(cmd_recv_buf, AT_ERROR, cmd_recv_buf_index))
        {
            if (++retry_times < 3)
                goto retry;
            at_dump_fail(cmd_recv_buf, cmd_recv_buf_index);
            return 0;
        }

        HAL_Delay(1);
    }

    if (++retry_times < 3)
        goto retry;
    at_dump_fail(cmd_recv_buf, cmd_recv_buf_index);
    return 0;
}

/* P1 辅助:只收不发,轮询接收缓冲直到出现 expect 子串或超时(ms)。
 * 用于"刚发完命令/数据、只需等模块确认"的场景,替代固定 HAL_Delay 盲等:
 * 模块确认到达即返回,弱网下最多等满 timeout_ms 兜底。
 * 返回 1=命中,0=超时。 */
static uint8_t wait_resp(const char *expect, uint16_t timeout_ms)
{
    char buf[256] = {0};
    uint16_t idx = 0;
    uint16_t n = 0;
    uint16_t i = 0;
    uint8_t data = 0;
    uint16_t expect_len = strlen(expect);
    uint16_t keep = (expect_len > 0) ? (uint16_t)(expect_len - 1) : 0;
    uint32_t start_tick = HAL_GetTick();

    while ((HAL_GetTick() - start_tick) < timeout_ms)
    {
        n = ringbuffer_space_len(&at_ringbuf);
        if (n == 0)
        {
            HAL_Delay(1);
            continue;
        }
        for (i = 0; i < n; i++)
        {
            ringbuffer_getchar(&at_ringbuf, &data);
            /* 缓冲满则滑窗：保留末尾 expect_len-1 字节、丢弃更早内容，保证跨越
             * 丢弃边界的 expect 仍能拼出被命中(原实现满 255B 后直接停止追加，
             * 期望串若在其后则永远匹配不到，只能磨满超时)。 */
            if (idx >= sizeof(buf) - 1)
            {
                if (keep > 0)
                {
                    memmove(buf, &buf[idx - keep], keep);
                }
                idx = keep;
            }
            buf[idx++] = (char)data;
        }
        buf[idx] = '\0';
        if (my_safe_strstr(buf, expect, idx))
        {
#if RPD_4G_RECV_ENABLE
            /* 命令应答里若混进了平台下行 URC(接收窗开启前到达)，救进残留缓冲供
             * 随后接收窗解析，避免连同应答一起被丢弃。无 URC 则无副作用。 */
            stash_downlink_urc(buf, idx);
#endif
            return 1;
        }
    }
    return 0;
}

#if RPD_4G_RECV_ENABLE
/* 把 AT 环形缓冲里已到的字节搬进线性缓冲，按下标解析。
 * 下行载荷可能是二进制(可含 0x00)，不能只靠字符串函数定位数据体。 */
static void pump_at_ringbuf(uint8_t *buf, uint16_t *idx, uint16_t buf_size)
{
    uint16_t n = ringbuffer_space_len(&at_ringbuf);
    uint16_t i = 0;
    uint8_t data = 0;

    for (i = 0; i < n; i++)
    {
        ringbuffer_getchar(&at_ringbuf, &data);
        if (*idx < buf_size - 1)
        {
            buf[(*idx)++] = data;
        }
    }
}

/* 等待并读取云平台经 TCP 下发的数据(须在 MIPCLOSE 之前调用)。
 * timeout_ms 内没等到 recv URC 即返回 0(平台无下行是常态)；
 * 等到 URC 后的解析/读取另用 1s 兜底超时，不占用该窗口。
 * 兼容缓存模式(URC 只报长度，MIPREAD 读取)与直吐模式(URC 直接带数据)。
 * 数据拷入 out_buf(最多 out_max 字节，超长截断)，返回实际字节数。
 * 本帧数据体之后的剩余字节转存 s_dl_residual，供下次调用解析下一条粘接帧。 */
static uint16_t recv_4g_module(uint8_t *out_buf, uint16_t out_max, uint32_t timeout_ms)
{
    uint8_t buf[256] = {0};
    uint16_t idx = 0;
    uint32_t elapsed = 0;
    char *urc = NULL;
    char *p = NULL;
    uint16_t data_len = 0;
    uint16_t orig_len = 0;
    uint16_t real_len = 0;
    uint16_t data_off = 0;
    uint16_t frame_end = 0;
    uint16_t digit_cnt = 0;
    uint8_t read_cmd[20] = {0};
    uint16_t n = 0;
    uint32_t start_tick = HAL_GetTick();

    /* 载入上次调用剩下的残留字节(可能含尚未解析的下一帧)，放在 buf 开头 */
    if (s_dl_residual_len > 0)
    {
        n = s_dl_residual_len;
        if (n > sizeof(buf) - 1)
        {
            n = sizeof(buf) - 1;
        }
        memcpy(buf, s_dl_residual, n);
        idx = n;
        s_dl_residual_len = 0;
    }

    /* 1. 等下行 URC 出现(先找直吐模式 rtcp，再找缓存模式 recv，两头等长)。
     *    残留里可能已含 URC，故每轮 pump 后立即判定。 */
    for (;;)
    {
        pump_at_ringbuf(buf, &idx, sizeof(buf));
        urc = my_safe_strstr((const char *)buf, RECV_URC_HEAD, idx);
        if (urc == NULL)
        {
            urc = my_safe_strstr((const char *)buf, RECV_URC_HEAD_BUFFERED, idx);
        }
        if (urc)
        {
            break;
        }
        if ((HAL_GetTick() - start_tick) >= timeout_ms)
        {
            break;
        }
        HAL_Delay(1);
    }
    if (urc == NULL)
    {
        /* 窗口内没等到 recv URC。若期间串口有字节到达，原样 dump 出来：
         * 用于区分"平台确实没下发"与"下发了但 URC 格式对不上"。 */
        if (idx > 0)
        {
            uint16_t j = 0;
            RPD_DEBUG_PRINTF("[4G] recv window got %u bytes but no recv URC:", idx);
            for (j = 0; j < idx; j++)
            {
                RPD_DEBUG_PRINTF(" %02x", buf[j]);
            }
            RPD_DEBUG_PRINTF("\r\n");
        }
        return 0;
    }

    /* 2. 等长度字段完整(数字后出现分隔符；'\0' 只说明后续字节未到，继续等) */
    p = urc + strlen(RECV_URC_HEAD);
    elapsed = 0;
    while (elapsed < 1000)
    {
        digit_cnt = 0;
        while (p[digit_cnt] >= '0' && p[digit_cnt] <= '9')
        {
            digit_cnt++;
        }
        if (digit_cnt > 0 && p[digit_cnt] != '\0')
        {
            break;
        }
        HAL_Delay(1);
        elapsed++;
        pump_at_ringbuf(buf, &idx, sizeof(buf));
    }
    /* 长度字段后必须已到有效分隔符：直吐模式为 ','、缓存模式为 '\r'。超时后仍
     * 是 '\0'(未到)说明帧不完整，直接丢弃——不能误当缓存模式发 MIPREAD 打乱
     * 直吐模式的数据流(原实现此处只判 digit_cnt，'\0' 会落进 else 缓存分支)。 */
    if (digit_cnt == 0 || (p[digit_cnt] != ',' && p[digit_cnt] != '\r'))
    {
        return 0;
    }
    data_len = string_to_num(p);
    if (data_len == 0)
    {
        return 0;
    }
    RPD_DEBUG_PRINTF("[4G] recv URC, len=%u\r\n", data_len);

    if (p[digit_cnt] == ',')
    {
        /* 直吐模式：数据紧跟在长度后的逗号之后 */
        data_off = (uint16_t)((uint8_t *)&p[digit_cnt + 1] - buf);
    }
    else
    {
        /* 缓存模式：发 AT+MIPREAD=0,<len> 读取，
         * 应答 "+MIPREAD: 0,<real_len>\r\n<data>" */
        memcpy(read_cmd, "AT+MIPREAD=0,", 13);
        n = 13;
        if (data_len >= 100)
        {
            read_cmd[n++] = '0' + (uint8_t)((data_len / 100) % 10);
        }
        if (data_len >= 10)
        {
            read_cmd[n++] = '0' + (uint8_t)((data_len / 10) % 10);
        }
        read_cmd[n++] = '0' + (uint8_t)(data_len % 10);
        read_cmd[n++] = '\r';
        read_cmd[n++] = '\n';
        HAL_UART_Transmit(&huart2, read_cmd, n, 1000);

        elapsed = 0;
        p = NULL;
        while (elapsed < 1000)
        {
            pump_at_ringbuf(buf, &idx, sizeof(buf));
            p = my_safe_strstr((const char *)buf, READ_DATA_HEAD, idx);
            if (p)
            {
                p += strlen(READ_DATA_HEAD);
                digit_cnt = 0;
                while (p[digit_cnt] >= '0' && p[digit_cnt] <= '9')
                {
                    digit_cnt++;
                }
                /* 长度字段后必须已收到完整 "\r\n" 才能确定数据体起点 */
                if (digit_cnt > 0 && p[digit_cnt] == '\r' && p[digit_cnt + 1] == '\n')
                {
                    break;
                }
                p = NULL;
            }
            HAL_Delay(1);
            elapsed++;
        }
        if (p == NULL)
        {
            RPD_DEBUG_PRINTF("[4G] MIPREAD no resp\r\n");
            return 0;
        }
        real_len = string_to_num(p);
        if (real_len == 0)
        {
            return 0;
        }
        if (real_len < data_len)
        {
            data_len = real_len;
        }
        data_off = (uint16_t)((uint8_t *)&p[digit_cnt + 2] - buf);
    }

    /* orig_len = 本帧原始数据长度(定帧尾/残留边界)；data_len = 截断后拷出长度。 */
    orig_len = data_len;
    if (data_len > out_max)
    {
        data_len = out_max;
    }
    frame_end = (uint16_t)(data_off + orig_len);

    /* 3. 等本帧数据体收齐：优先等到整帧到达(idx>=frame_end)以便正确切出帧尾残留；
     *    buf 装不下整帧或超时则尽力，至少凑够 data_len 供 out_buf。 */
    elapsed = 0;
    while (elapsed < 1000 && idx < frame_end)
    {
        if (idx >= sizeof(buf) - 1)
        {
            break;
        }
        HAL_Delay(1);
        elapsed++;
        pump_at_ringbuf(buf, &idx, sizeof(buf));
    }

    /* 本帧数据体之后的字节(同一突发里粘接的下一条帧)转存残留，供下次调用解析 */
    if (idx > frame_end)
    {
        s_dl_residual_len = (uint16_t)(idx - frame_end);
        if (s_dl_residual_len > sizeof(s_dl_residual))
        {
            s_dl_residual_len = sizeof(s_dl_residual);
        }
        memcpy(s_dl_residual, &buf[frame_end], s_dl_residual_len);
    }

    /* 数据体不足(帧未收齐或被 buf 截断)：有多少取多少 */
    if (idx < data_off + data_len)
    {
        data_len = (idx > data_off) ? (uint16_t)(idx - data_off) : 0;
    }
    if (data_len == 0)
    {
        return 0;
    }
    memcpy(out_buf, &buf[data_off], data_len);
    return data_len;
}
#endif  /* RPD_4G_RECV_ENABLE */

/* ===================== Modbus 从机(下行指令)处理 ===================== */
/* 帧格式与字节序(对照协议文档 8.1/8.2 及平台实发帧核对)：
 *   寄存器地址/数量：高字节在前，如 1B 00 = 0x1B00；
 *   数据字：AB(高字节在前)。注：文档写的是"前低后高(CDAB)"，但平台实发的
 *     读请求为标准大端、上行帧也一直是高字节在前且平台解析正常，故取 AB；
 *   CRC16(多项式 0xA001)：低字节在前(与平台实发请求帧一致)。 */
#define MODBUS_FUNC_READ            0x03
#define MODBUS_FUNC_WRITE           0x10
#define MODBUS_EXC_ILLEGAL_FUNC     0x01    /* 异常码：不支持的功能码 */
#define MODBUS_EXC_ILLEGAL_ADDR     0x02    /* 异常码：寄存器地址越界 */
#define MODBUS_EXC_ILLEGAL_VALUE    0x03    /* 异常码：数量/字节数不合法 */

/* 经已打开的 TCP 连接(id=0)发送原始字节，提示符模式 MIPSEND。
 * 仅供下行应答使用：调用时机必须在 send_4g_module 的接收窗口内(MIPCLOSE 前)，
 * 此时连接仍有效。返回 1=模块回 OK，0=失败(提示符/OK 超时)。 */
static uint8_t tcp_send_raw(const uint8_t *data, uint16_t len)
{
    uint8_t cmd[20] = {0};
    uint8_t n = 0;

    memcpy(cmd, "AT+MIPSEND=0,", 13);
    n = 13;
    if (len >= 100)
    {
        cmd[n++] = '0' + (uint8_t)((len / 100) % 10);
    }
    if (len >= 10)
    {
        cmd[n++] = '0' + (uint8_t)((len / 10) % 10);
    }
    cmd[n++] = '0' + (uint8_t)(len % 10);
    cmd[n++] = '\r';
    cmd[n++] = '\n';

    if (at_cmd_send((const char *)cmd, ">") == 0)
    {
        RPD_DEBUG_PRINTF("[MB] MIPSEND prompt timeout\r\n");
        return 0;
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)data, len, 1000);
    return wait_resp(AT_OK, 1000);
}

/* 校验帧尾 CRC(低字节在前)。失败打印计算值/收到值便于排查字节序问题。 */
static uint8_t modbus_check_crc(uint8_t *frame, uint16_t frame_len)
{
    uint16_t calc = crc_calculate(frame, frame_len - 2);
    uint16_t recv = (uint16_t)frame[frame_len - 2] | ((uint16_t)frame[frame_len - 1] << 8);

    if (calc != recv)
    {
        RPD_DEBUG_PRINTF("[MB] CRC err: calc=%04x recv=%04x, drop\r\n", calc, recv);
        return 0;
    }
    return 1;
}

/* 打印并发送应答帧，统一出口便于抓下行调试日志 */
static void modbus_send_resp(uint8_t *resp, uint16_t len)
{
    uint16_t i = 0;

    RPD_DEBUG_PRINTF("[MB] tx resp(%u):", len);
    for (i = 0; i < len; i++)
    {
        RPD_DEBUG_PRINTF(" %02x", resp[i]);
    }
    RPD_DEBUG_PRINTF("\r\n");

    if (tcp_send_raw(resp, len))
    {
        RPD_DEBUG_PRINTF("[MB] resp sent ok\r\n");
    }
    else
    {
        RPD_DEBUG_PRINTF("[MB] resp send FAILED\r\n");
    }
}

/* Modbus 标准异常应答：功能码最高位置 1 + 异常码 */
static void modbus_send_exception(uint8_t func, uint8_t exc_code)
{
    uint8_t resp[5] = {0};
    uint16_t crc = 0;

    resp[0] = MODBUS_DEV_ADDR;
    resp[1] = func | 0x80;
    resp[2] = exc_code;
    crc = crc_calculate(resp, 3);
    resp[3] = crc & 0xff;
    resp[4] = crc >> 8;
    RPD_DEBUG_PRINTF("[MB] exception: func=%02x code=%02x\r\n", func, exc_code);
    modbus_send_resp(resp, 5);
}

/* 按地址取单个寄存器当前值(遥测窗口 + 配置窗口)，越界返回 0(调用前已做范围检查) */
static uint16_t modbus_reg_read(uint16_t reg_addr)
{
    switch (reg_addr)
    {
    case 0x0000: return (uint16_t)last_temp10[0];
    case 0x0001: return (uint16_t)last_temp10[1];
    case 0x0002: return (uint16_t)last_temp10[2];
    case 0x0003: return last_bat;
    case 0x0004: return send_times;
    case 0x0005: return last_csq;
    default:
        if (reg_addr >= MODBUS_CFG_REG_BASE &&
            reg_addr < MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM)
        {
            return modbus_cfg_regs[reg_addr - MODBUS_CFG_REG_BASE];
        }
        return 0;
    }
}

uint16_t modbus_get_cfg_reg(uint16_t reg_addr)
{
    if (reg_addr >= MODBUS_CFG_REG_BASE &&
        reg_addr < MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM)
    {
        return modbus_cfg_regs[reg_addr - MODBUS_CFG_REG_BASE];
    }
    return 0;
}

void modbus_set_cfg_reg(uint16_t reg_addr, uint16_t value)
{
    /* 只更新寄存器缓存，不置 g_period_dirty：dirty 事件专指"平台下发"，
     * 本接口是设备侧回填，若误置会触发一次多余的生效+EEPROM 写并提前
     * 结束上电配置阶段。 */
    if (reg_addr >= MODBUS_CFG_REG_BASE &&
        reg_addr < MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM)
    {
        modbus_cfg_regs[reg_addr - MODBUS_CFG_REG_BASE] = value;
    }
}

uint8_t modbus_take_period_update(uint16_t *seconds)
{
    if (!g_period_dirty)
    {
        return 0;
    }
    g_period_dirty = 0;
    *seconds = g_period_new;
    return 1;
}

/* 处理下行缓冲中从 data 起的一条 Modbus 帧，返回本帧消耗的字节数(含 CRC)。
 * 返回 0 = 无法继续解析后续帧(剩余不足一帧/地址不符/功能码未知/CRC 错)，调用方停止；
 * 返回 >0 = 本帧已处理(含协议异常应答)，调用方可从该偏移继续解析下一条粘接帧。
 * 字节序：寄存器地址/数量高字节在前；数据字 AB；CRC 低字节在前(见文件头注释)。 */
static uint16_t modbus_handle_one_frame(uint8_t *data, uint16_t len)
{
    uint16_t i = 0;
    uint8_t func = 0;
    uint16_t reg_addr = 0;
    uint16_t reg_cnt = 0;
    uint8_t byte_cnt = 0;
    uint16_t frame_len = 0;
    uint16_t val = 0;
    /* 最大应答：0x03 一次读满遥测区+配置窗口(两区连续) */
    uint8_t resp[3 + 2 * (MODBUS_TELE_REG_NUM + MODBUS_CFG_REG_NUM) + 2] = {0};
    uint16_t n = 0;
    uint16_t crc = 0;

    if (len < 8)
    {
        RPD_DEBUG_PRINTF("[MB] frame too short(%u), drop\r\n", len);
        return 0;
    }
    if (data[0] != MODBUS_DEV_ADDR)
    {
        RPD_DEBUG_PRINTF("[MB] dev addr %02x != %02x, drop\r\n", data[0], MODBUS_DEV_ADDR);
        return 0;
    }

    func = data[1];
    if (func == MODBUS_FUNC_WRITE)
    {
        /* 帧: 地址(1)+功能码(1)+寄存器地址(2)+数量(2)+字节数(1)+数据(N)+CRC(2) */
        byte_cnt = data[6];
        frame_len = 9 + byte_cnt;
        if (len < frame_len)
        {
            RPD_DEBUG_PRINTF("[MB] 0x10 incomplete: need %u got %u, drop\r\n", frame_len, len);
            return 0;
        }
        if (!modbus_check_crc(data, frame_len))
        {
            return 0;
        }

        reg_addr = ((uint16_t)data[2] << 8) | data[3];
        reg_cnt  = ((uint16_t)data[4] << 8) | data[5];
        RPD_DEBUG_PRINTF("[MB] write req: reg=0x%04x cnt=%u bytes=%u\r\n", reg_addr, reg_cnt, byte_cnt);

        if (reg_cnt == 0 || byte_cnt != reg_cnt * 2)
        {
            RPD_DEBUG_PRINTF("[MB] cnt(%u)/bytes(%u) mismatch\r\n", reg_cnt, byte_cnt);
            modbus_send_exception(func, MODBUS_EXC_ILLEGAL_VALUE);
            return frame_len;   /* CRC 已过、帧长可信，异常应答后继续下一帧 */
        }
        if (reg_addr < MODBUS_CFG_REG_BASE ||
            (uint32_t)reg_addr + reg_cnt > MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM)
        {
            RPD_DEBUG_PRINTF("[MB] reg 0x%04x+%u outside writable [0x%04x..0x%04x]\r\n",
                             reg_addr, reg_cnt,
                             (uint16_t)MODBUS_CFG_REG_BASE,
                             (uint16_t)(MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM - 1));
            modbus_send_exception(func, MODBUS_EXC_ILLEGAL_ADDR);
            return frame_len;
        }

        for (i = 0; i < reg_cnt; i++)
        {
            /* 数据字 AB(高字节在前)；若平台写入值出现高低互换，改回低字节在前 */
            val = ((uint16_t)data[7 + 2 * i] << 8) | data[8 + 2 * i];
            modbus_cfg_regs[reg_addr - MODBUS_CFG_REG_BASE + i] = val;
            RPD_DEBUG_PRINTF("[MB] reg 0x%04x <= 0x%04x (%u)\r\n", reg_addr + i, val, val);
            if (reg_addr + i == MODBUS_REG_REPORT_PERIOD)
            {
                g_period_new = val;
                g_period_dirty = 1;
            }
        }

        /* 应答(文档 8.2)：回显 地址+功能码+寄存器地址+写入数量，CRC 前低后高 */
        resp[n++] = MODBUS_DEV_ADDR;
        resp[n++] = func;
        resp[n++] = data[2];
        resp[n++] = data[3];
        resp[n++] = data[4];
        resp[n++] = data[5];
        crc = crc_calculate(resp, n);
        resp[n++] = crc & 0xff;
        resp[n++] = crc >> 8;
        modbus_send_resp(resp, n);
        return frame_len;
    }
    else if (func == MODBUS_FUNC_READ)
    {
        /* 帧: 地址(1)+功能码(1)+起始地址(2)+数量(2)+CRC(2) = 8 字节 */
        frame_len = 8;
        if (!modbus_check_crc(data, frame_len))
        {
            return 0;
        }

        reg_addr = ((uint16_t)data[2] << 8) | data[3];
        reg_cnt  = ((uint16_t)data[4] << 8) | data[5];
        RPD_DEBUG_PRINTF("[MB] read req: reg=0x%04x cnt=%u\r\n", reg_addr, reg_cnt);

        if (reg_cnt == 0 || reg_cnt > MODBUS_TELE_REG_NUM + MODBUS_CFG_REG_NUM)
        {
            RPD_DEBUG_PRINTF("[MB] read cnt %u invalid\r\n", reg_cnt);
            modbus_send_exception(func, MODBUS_EXC_ILLEGAL_VALUE);
            return frame_len;
        }
        /* 遥测区(0 起)与配置窗口连续，读范围只需不越过配置窗口末尾，允许跨区 */
        if ((uint32_t)reg_addr + reg_cnt > MODBUS_CFG_REG_BASE + MODBUS_CFG_REG_NUM)
        {
            RPD_DEBUG_PRINTF("[MB] read reg 0x%04x+%u out of range\r\n", reg_addr, reg_cnt);
            modbus_send_exception(func, MODBUS_EXC_ILLEGAL_ADDR);
            return frame_len;
        }

        /* 应答：地址+功能码+字节数+数据(AB,与上行帧一致)+CRC(低字节在前) */
        resp[n++] = MODBUS_DEV_ADDR;
        resp[n++] = func;
        resp[n++] = (uint8_t)(reg_cnt * 2);
        for (i = 0; i < reg_cnt; i++)
        {
            val = modbus_reg_read(reg_addr + i);
            RPD_DEBUG_PRINTF("[MB] reg 0x%04x => 0x%04x (%u)\r\n", reg_addr + i, val, val);
            resp[n++] = val >> 8;
            resp[n++] = val & 0xff;
        }
        crc = crc_calculate(resp, n);
        resp[n++] = crc & 0xff;
        resp[n++] = crc >> 8;
        modbus_send_resp(resp, n);
        return frame_len;
    }
    else
    {
        /* 功能码未知：无法确定帧长、无从定位下一帧边界，应答异常后停止 */
        RPD_DEBUG_PRINTF("[MB] unsupported func 0x%02x\r\n", func);
        modbus_send_exception(func, MODBUS_EXC_ILLEGAL_FUNC);
        return 0;
    }
}

/* 云平台下行数据处理：按 Modbus RTU 从机协议解析(协议文档 8.1/8.2)。
 * 支持一次 TCP 下行里粘接多条 Modbus 帧(如先 0x03 读、再 0x10 写周期)：逐帧
 * 处理，每帧各自 CRC 校验并原路应答；某帧无法定长/校验失败即停止解析剩余字节。 */
void cloud_data_handler(uint8_t *data, uint16_t len)
{
    uint16_t i = 0;
    uint16_t offset = 0;
    uint16_t consumed = 0;

    RPD_DEBUG_PRINTF("[4G] downlink %u bytes:", len);
    for (i = 0; i < len; i++)
    {
        RPD_DEBUG_PRINTF(" %02x", data[i]);
    }
    RPD_DEBUG_PRINTF("\r\n");

    while (offset < len)
    {
        consumed = modbus_handle_one_frame(&data[offset], (uint16_t)(len - offset));
        if (consumed == 0)
        {
            break;
        }
        offset += consumed;
    }
}

void send_4g_module(const int16_t *temp10, uint16_t bat_voltage, uint8_t boot_cfg_phase)
{
    uint8_t ret = 0;
    uint8_t heart_beat[] = "AT+MIPSEND=0,39,\"#123456789012345,12345678901234567890**\"\r\n";
    /* 数据帧实际长度 = 3(头) + 12(载荷) + 2(CRC) + 2(\r\n) = 19 字节，
     * 载荷 = 温度1(2) 温度2(2) 温度3(2) 电池(2) 次数(2) 信号(2)。
     * 提示符模式：AT+MIPSEND=<id>,<len>\r\n -> 等待 '>' -> 发送原始数据 */
    const char *send_hex_cmd = "AT+MIPSEND=0,19\r\n";
    uint8_t send_data_cmd[32] = {0};
    uint8_t send_data_index = 0;
    uint16_t crc_data = 0;
    uint8_t signal_quality[3] = {0};
    int16_t signal = 0;
    uint8_t ch = 0;

    RPD_DEBUG_VPRINTF("[4G] send start: T1=%d T2=%d T3=%d (0.1C) bat=%u(0.01V)\r\n",
                      temp10[0], temp10[1], temp10[2], bat_voltage);

#if RPD_4G_RECV_ENABLE
    /* 本轮开始即清上一轮下行残留；本轮 AT 交互期间(wait_resp)救下的平台下行
     * URC 会累积到残留缓冲，供后面的接收窗解析。 */
    recv_reset_residual();
#endif

    ret = at_cmd_send(CHECK_MODULE_ONLINE, AT_OK);
    CHECK_RETURN("AT online");
    ret = at_cmd_send(CONNECT_CLOUD_PLATFORM, AT_OK);
    CHECK_RETURN("MIPOPEN");

    ret = get_module_param(GET_IMEI, GET_IMEI_HEAD, imei, sizeof(imei) - 1);
    CHECK_RETURN("get IMEI");
    ret = get_module_param(GET_ICCID, GET_ICCID_HEAD, iccid, sizeof(iccid) - 1);
    CHECK_RETURN("get MCCID");
    RPD_DEBUG_VPRINTF("[4G] MCCID=%s\r\n", iccid);
    ret = get_module_param(GET_SIGNAL_QUALITY, GET_SIGNAL_QUALITY_HEAD, signal_quality, 2);
    CHECK_RETURN("get CSQ");
    RPD_DEBUG_VPRINTF("[4G] imei=%s csq=%s\r\n", imei, signal_quality);
    memcpy(&heart_beat[18], imei, sizeof(imei) - 1);
    memcpy(&heart_beat[34], iccid, sizeof(iccid) - 1);
    /* P1: 删除固定 1s 盲等。前面 IMEI/ICCID/CSQ 三条查询的往返已给 TCP 足够
     * 的后台建连时间;at_cmd_send(MIPSTATE) 自带重试轮询——已 CONNECTED 立即
     * 命中返回,未连则自动重试,连上即走。建连快时每轮净省接近 1s,慢时持平。 */
    ret = at_cmd_send(GET_CONNECT_STATE, GET_CONNECT_STATE_COMP);
    CHECK_RETURN("TCP connected");
    /* 心跳判据用 AT_OK(模块发送确认)，不再用 ICCID：ICCID 已拼在命令里，
     * 回显开时命令回显即含 ICCID，会在模块真正处理前就误判成功。 */
    ret = at_cmd_send((const char *)heart_beat, AT_OK);
    CHECK_RETURN("heartbeat");
    ret = at_cmd_send(send_hex_cmd, ">");
    CHECK_RETURN("MIPSEND prompt");

    send_data_cmd[send_data_index++] = MODBUS_DEV_ADDR;
    send_data_cmd[send_data_index++] = MODBUS_FUNC_READ;
    send_data_cmd[send_data_index++] = 0x0C;  // 载荷长度：12字节（温度×3=6+电压2+次数2+信号2）
    /* 三路温度，单位 0.1℃，高字节在前；无效路为 TEMP_INVALID_VALUE(0x8000) */
    for (ch = 0; ch < TEMP_CH_NUM; ch++)
    {
        send_data_cmd[send_data_index++] = (uint8_t)((uint16_t)temp10[ch] >> 8);
        send_data_cmd[send_data_index++] = (uint8_t)((uint16_t)temp10[ch] & 0xff);
    }
    send_data_cmd[send_data_index++] = bat_voltage >> 8;
    send_data_cmd[send_data_index++] = bat_voltage & 0xff;
    send_times++;
    send_data_cmd[send_data_index++] = send_times >> 8;
    send_data_cmd[send_data_index++] = send_times & 0xff;
    signal = string_to_num((const char *)signal_quality);
    send_data_cmd[send_data_index++] = signal >> 8;
    send_data_cmd[send_data_index++] = signal & 0xff;
    /* 刷新 Modbus 遥测寄存器缓存(0x0000~0x0005)，供平台 0x03 读取 */
    for (ch = 0; ch < TEMP_CH_NUM; ch++)
    {
        last_temp10[ch] = temp10[ch];
    }
    last_bat = bat_voltage;
    last_csq = (uint16_t)signal;
    crc_data = crc_calculate(send_data_cmd, send_data_index);
    send_data_cmd[send_data_index++] = crc_data >> 8;
    send_data_cmd[send_data_index++] = crc_data & 0xff;
    send_data_cmd[send_data_index++] = 0x0d;
    send_data_cmd[send_data_index++] = 0x0a;

#if RPD_DEBUG_ENABLE && RPD_DEBUG_VERBOSE
    {
        uint8_t dbg_i = 0;
        RPD_DEBUG_PRINTF("[4G] tx frame(%u):", send_data_index);
        for (dbg_i = 0; dbg_i < send_data_index; dbg_i++)
        {
            RPD_DEBUG_PRINTF(" %02x", send_data_cmd[dbg_i]);
        }
        RPD_DEBUG_PRINTF("\r\n");
    }
#endif

    HAL_UART_Transmit(&huart2, send_data_cmd, send_data_index, 1000);
    /* P1: 用"等模块回 OK"替代固定 1s 盲等。MIPSEND 提示符模式下,17 字节数据
     * 交给协议栈后模块回 OK,通常几十 ms 即返回;弱网兜底最多等 1s。即使未等到
     * OK 也继续关连接(容错),不改变原有失败处理路径。每轮典型净省约 0.9s。 */
    ret = wait_resp(AT_OK, 1000);
    RPD_DEBUG_VPRINTF("[4G] data sent, OK %s\r\n", ret ? "received" : "timeout");
    (void)ret;

#if RPD_4G_RECV_ENABLE
    /* 发送成功后、关连接前，每轮都开一个下行接收窗口，最大化平台配置成功率。
     * 窗口内循环收取多帧(平台可能先 0x03 读、再 0x10 写)，收到上报周期即提前结束
     * (见循环内 g_period_dirty 判定)，尽快关连接进入该周期休眠。 */
    {
        uint8_t cloud_data[RPD_4G_RECV_MAX_LEN] = {0};
        uint16_t cloud_len = 0;
        uint8_t frame_cnt = 0;
        uint32_t window_start = HAL_GetTick();
        uint32_t window_elapsed = 0;
        uint32_t attempt_timeout = 0;

        for (;;)
        {
            window_elapsed = HAL_GetTick() - window_start;
            if (window_elapsed >= RPD_4G_RECV_WINDOW_MS)
            {
                break;
            }
            /* 本次等待下行的超时：配置阶段用满剩余窗口(保配置成功率)；稳态最多只等
             * RPD_4G_RECV_IDLE_MS——平台静默这么久即判本轮无配置、提前关窗(保周期精度)。
             * 平台若在此期间下发，收到一帧后回到循环重新给一整段静默预算，等于按帧续期，
             * 直到平台静默满 RPD_4G_RECV_IDLE_MS 或累计到达 RPD_4G_RECV_WINDOW_MS 上限。 */
            attempt_timeout = RPD_4G_RECV_WINDOW_MS - window_elapsed;
            if (!boot_cfg_phase && attempt_timeout > RPD_4G_RECV_IDLE_MS)
            {
                attempt_timeout = RPD_4G_RECV_IDLE_MS;
            }
            cloud_len = recv_4g_module(cloud_data, sizeof(cloud_data), attempt_timeout);
            if (cloud_len == 0)
            {
                break;
            }
            frame_cnt++;
            cloud_data_handler(cloud_data, cloud_len);
            /* 平台已下发上报周期(g_period_dirty 置位=配置完成)：立即结束接收窗，
             * 尽快关连接、让 main 生效新周期并进入该周期的休眠定时上报，不再空等
             * 剩余窗口。合法性由 main 侧 modbus_take_period_update 判定。 */
            if (g_period_dirty)
            {
                RPD_DEBUG_PRINTF("[4G] period configured, end recv window early\r\n");
                break;
            }
        }
        if (frame_cnt == 0)
        {
            RPD_DEBUG_PRINTF("[4G] no downlink in %u ms\r\n",
                             (unsigned)(HAL_GetTick() - window_start));
        }
        else
        {
            RPD_DEBUG_PRINTF("[4G] recv window done, %u frame(s) handled\r\n", frame_cnt);
        }
    }
#endif

    at_cmd_send("AT+MIPCLOSE=0\r\n", AT_OK);  /* 主动关闭TCP连接，避免云平台连接状态残留 */
    return;

fail_cleanup:
#if RPD_DEBUG_ENABLE
    /* 失败轮先速查一遍 SIM/信号/注网/PDP 并打印再清理，
     * 定位根因(欠压掉 SIM / 无信号 / 未注网)比清理更要紧。 */
    at_diag_net_status();
#endif
    /* 任一步失败也发一次 MIPCLOSE 再退：若本轮 MIPOPEN 已开了 socket 0，
     * 不关会让下一轮 MIPOPEN 被残留连接顶住(ERROR)连锁失败；
     * socket 本就没开时该命令只是快速回 ERROR，无副作用。 */
    at_cmd_send("AT+MIPCLOSE=0\r\n", AT_OK);
}

/* ---- 冷启动辅助：等模块 boot 完成并完成网络注册 ----
 * 本板 PB8->模块 D/P 的 R5 未贴，无法用 D/P 让模块保持注网休眠，因此每轮
 * 上报都要给模块重新上电，上电后必须等它 boot 完(串口能应答 AT)并注册上
 * 网络(+CEREG stat=1/5)才有可能建 TCP。直接开打的话，MIPOPEN 会因未注网
 * 连吃几个 ERROR，白白浪费重试预算。 */
#define GET_CEREG                   "AT+CEREG?\r\n"
#define CEREG_HEAD                  "+CEREG: "

/* 发一条命令并把应答收进 buf，直到命中 stop_at 或超时。返回收到的字节数。
 * 与 at_cmd_send 的区别：不重试、超时可控、把原始应答交回给调用方自行判定，
 * 用于冷启动阶段(模块可能还没起来，重试节奏由外层的总时间预算控制)。 */
static uint16_t at_collect(const char *cmd, char *buf, uint16_t buf_size,
                           uint16_t timeout_ms, const char *stop_at)
{
    uint16_t idx = 0;
    uint16_t n = 0;
    uint16_t i = 0;
    uint8_t  data = 0;
    uint32_t t0;

    /* 清掉上一条命令的残留/模块自发的启动 URC，避免被当成本次应答 */
    while (ringbuffer_space_len(&at_ringbuf) > 0)
    {
        ringbuffer_getchar(&at_ringbuf, &data);
    }
    memset(buf, 0, buf_size);

    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, strlen(cmd), 1000);

    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        n = ringbuffer_space_len(&at_ringbuf);
        if (n == 0)
        {
            HAL_Delay(1);
            continue;
        }
        for (i = 0; i < n; i++)
        {
            ringbuffer_getchar(&at_ringbuf, &data);
            if (idx < buf_size - 1)     /* 末字节留给 '\0' 哨兵 */
            {
                buf[idx++] = (char)data;
            }
        }
        if (stop_at != NULL && my_safe_strstr(buf, stop_at, idx))
        {
            break;
        }
    }
    return idx;
}

/* 解析 "+CEREG: <n>,<stat>"：stat=1(本网注册) 或 5(漫游注册) 视为已注网。
 * 不用简单的 strstr(",1")：stat=2 的应答里可能带 tac/ci/AcT 字段，
 * 其中的逗号数字会误命中。 */
static uint8_t cereg_is_registered(const char *buf, uint16_t len)
{
    const char *p = my_safe_strstr(buf, CEREG_HEAD, len);

    if (p == NULL)
    {
        return 0;
    }
    p += strlen(CEREG_HEAD);        /* 指向 <n> */
    if (p[0] == '\0' || p[1] != ',')
    {
        return 0;                   /* 不是期望的 <n>,<stat> 格式 */
    }
    return (p[2] == '1' || p[2] == '5') ? 1U : 0U;
}

uint8_t wait_4g_network(uint32_t timeout_ms)
{
    char buf[128] = {0};
    uint16_t len = 0;
    uint32_t t0 = HAL_GetTick();
    uint8_t at_alive = 0;

    /* 阶段1：等模块 boot 完、串口能应答 AT(冷启动通常数秒)。 */
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        len = at_collect(CHECK_MODULE_ONLINE, buf, sizeof(buf), 500, AT_OK);
        if (my_safe_strstr(buf, AT_OK, len))
        {
            at_alive = 1;
            break;
        }
    }
    if (!at_alive)
    {
        RPD_DEBUG_PRINTF("[4G] no AT response in %u ms (power/uart?)\r\n",
                         (unsigned)(HAL_GetTick() - t0));
        return 0;
    }
    RPD_DEBUG_VPRINTF("[4G] AT alive after %u ms\r\n", (unsigned)(HAL_GetTick() - t0));

    /* 阶段2：等 EPS 注册完成。每次查询最多等 1s，查完歇 500ms 再查，
     * 直到注册成功或耗尽总预算。 */
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        len = at_collect(GET_CEREG, buf, sizeof(buf), 1000, AT_OK);
        if (cereg_is_registered(buf, len))
        {
            RPD_DEBUG_VPRINTF("[4G] registered after %u ms\r\n",
                              (unsigned)(HAL_GetTick() - t0));
            return 1;
        }
        HAL_Delay(500);
    }

    at_print_raw("cereg", buf, len);
    RPD_DEBUG_PRINTF("[4G] not registered in %u ms\r\n", (unsigned)timeout_ms);
    return 0;
}

uint8_t enable_4g_sleep(void)
{
    /* 先确认模块在线再发睡眠配置，避免 boot 未完成时白发一次。 */
    if (at_cmd_send(CHECK_MODULE_ONLINE, AT_OK) == 0)
    {
        return 0;
    }
    return at_cmd_send(ENABLE_SLEEP_MODE, AT_OK);
}
