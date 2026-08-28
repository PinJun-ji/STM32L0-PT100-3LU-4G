//JHM1203 related definitions (三路 PT100 版)

#ifndef __JHM1203_H
#define __JHM1203_H

#include "main.h"   /* STM32L0 HAL：提供 uint8_t/int16_t/int32_t 等类型 */

	/* ------------------------------------------------------------------
	 * 本板挂三片 JHM1203(U5/U7/U8)，各自独占一组软件 I2C，共用同一从机
	 * 地址(0xF0)，互不干扰：
	 *   通道0 -> I2C1: SCL=PB6  SDA=PB7   (U5, CN2)
	 *   通道1 -> I2C2: SCL=PB10 SDA=PB11  (U7, CN4)
	 *   通道2 -> I2C3: SCL=PB13 SDA=PB12  (U8, CN6)
	 * 三片的电源统一由 POWER_1203(PA12) 直接 IO 供电，见 main.h。
	 * ------------------------------------------------------------------ */
	#define JHM_CH_NUM     3U          /* PT100 通道数 */
	#define JHM_CH_1       0U
	#define JHM_CH_2       1U
	#define JHM_CH_3       2U

	/* ------------------------------------------------------------------
	 * PT100 量程到温度的线性映射端点（单位：℃）。
	 * JHM_process() 把电桥归一化比值 0.1~0.9 线性映射到
	 * [TEMPRETURE_L, TEMPRETURE_H]。请根据 PT100 前端实际量程标定修改，
	 * 该值只决定“原始温度”的量程，绝对精度可由上层标定算法进一步校正。
	 * 本工程在 main.h 中定义为 -50~200℃（优先生效）。
	 * ------------------------------------------------------------------ */
	#ifndef TEMPRETURE_L
	#define TEMPRETURE_L   (-10.0)
	#endif
	#ifndef TEMPRETURE_H
	#define TEMPRETURE_H   (80.0)
	#endif

	//JHM1203命令表定义_开始，客户请勿修改
	#define CMD_START_CM  0xa9   //进入命令模式命令
	#define CMD_START_NOM 0xa8    //进入NOR模式命令

	#define CMD_GET_CAL 0xac     //触发电桥(BM)和温度(TM)测量，返回24bit校准后的电桥和16bit校准后的温度，过采样率由OTP指定

	#define CMD_GET_CAL_S 0xb0  //触发电桥(BM)和温度(TM)测量，返回24bit校准后的电桥和16bit校准后的温度，可重新指定过采样率
	#define CAL_S_OSR_P_128x (0x0<<0) //设定GET_CAL_S命令的电桥过采样率128x
	#define CAL_S_OSR_P_64x (0x1<<0) //设定GET_CAL_S命令的电桥过采样率64x
	#define CAL_S_OSR_P_32x (0x2<<0) //设定GET_CAL_S命令的电桥过采样率32x
	#define CAL_S_OSR_P_16x (0x3<<0) //设定GET_CAL_S命令的电桥过采样率16x
	#define CAL_S_OSR_P_8x (0x4<<0) //设定GET_CAL_S命令的电桥过采样率8x
	#define CAL_S_OSR_P_4x (0x5<<0) //设定GET_CAL_S命令的电桥过采样率4x
	#define CAL_S_OSR_P_2x (0x6<<0) //设定GET_CAL_S命令的电桥过采样率2x
	#define CAL_S_OSR_P_1x (0x7<<0) //设定GET_CAL_S命令的电桥过采样率1x
	#define CAL_S_OSR_T_4x (0x0<<3) //设定GET_CAL_S命令的温度过采样率4x
	#define CAL_S_OSR_T_8x (0x1<<3) //设定GET_CAL_S命令的温度过采样率8x

	#define CMD_BM0 0xa0       //触发电桥测量(BM)，配置由OTP的0x14设定，返回24bit原始数据
	#define CMD_BM1 0xa1       //触发电桥测量(BM)，配置由命令所带参数设定，返回24bit原始数据
	#define CMD_BM_AZBM 0xa3   //触发电桥测量(BM)，配置由命令所带参数设定，返回24bit原始数据，经过 Auto-Zero校正过的电桥测量
	#define CMD_TM0 0xa4       //触发温度测量(TM)，配置由OTP的0x14设定，返回24bit原始数据
	#define CMD_TM1 0xa5       //触发温度测量(TM)，配置由命令所带参数设定，返回24bit原始数据
	//JHM1203命令表定义_结束

	//JHM1203参数配置值的对应关系定义，客户请勿修改
	#define GAIN_POLAR_P (0x1<<5) //增益极性为正，信号与物理量成正比关系
	#define GAIN_POLAR_N (0x0<<5) //增益极性为负，信号与物理量成反比关系

	#define VOFFSET_1 (0x00<<8) //偏置与输入范围为:1/16,[-1/16,15/16]
	#define VOFFSET_2 (0x01<<8) //偏置与输入范围为:2/16,[-2/16,14/16]
	#define VOFFSET_3 (0x02<<8) //偏置与输入范围为:3/16,[-3/16,13/16]
	#define VOFFSET_4 (0x03<<8) //偏置与输入范围为:4/16,[-4/16,12/16]
	#define VOFFSET_5 (0x04<<8) //偏置与输入范围为:5/16,[-5/16,11/16]
	#define VOFFSET_6 (0x05<<8) //偏置与输入范围为:6/16,[-6/16,10/16]
	#define VOFFSET_7 (0x06<<8) //偏置与输入范围为:7/16,[-7/16,9/16]
	#define VOFFSET_8 (0x07<<8) //偏置与输入范围为:8/16,[-8/16,8/16]

	#define GAIN1_12 (0x0<<0) //一级增益12倍
	#define GAIN1_20 (0x1<<0) //一级增益20倍
	#define GAIN1_30 (0x2<<0) //一级增益30倍
	#define GAIN1_40 (0x3<<0) //一级增益40倍

	#define GAIN2_1p1 (0x0<<2) //二级增益1.1倍
	#define GAIN2_1p2 (0x1<<2) //二级增益1.2倍
	#define GAIN2_1p3 (0x2<<2) //二级增益1.3倍
	#define GAIN2_1p4 (0x3<<2) //二级增益1.4倍
	#define GAIN2_1p5 (0x4<<2) //二级增益1.5倍
	#define GAIN2_1p6 (0x5<<2) //二级增益1.6倍
	#define GAIN2_1p7 (0x6<<2) //二级增益1.7倍
	#define GAIN2_1p8 (0x7<<2) //二级增益1.8倍

	#define OSR_P_128x (0x0<<11) //电桥过采样率128x，测量时间203ms
	#define OSR_P_64x (0x1<<11) //电桥过采样率64x，测量时间105ms
	#define OSR_P_32x (0x2<<11) //电桥过采样率32x，测量时间56ms
	#define OSR_P_16x (0x3<<11) //电桥过采样率16x，测量时间31ms
	#define OSR_P_8x (0x4<<11) //电桥过采样率8x，测量时间19ms
	#define OSR_P_4x (0x5<<11) //电桥过采样率4x，测量时间13ms
	#define OSR_P_2x (0x6<<11) //电桥过采样率2x，测量时间10ms
	#define OSR_P_1x (0x7<<11) //电桥过采样率1x，测量时间ms

	#define OSR_T_8x (0x0<<14) //温度过采样率8x
	#define OSR_T_16x (0x1<<14) //温度过采样率16x
	#define OSR_T_32x (0x2<<14) //温度过采样率32x
	#define OSR_T_64x (0x3<<14) //温度过采样率64x
	//参数配置值的对应关系定义_结束
	//============================================================

	/* 非阻塞温度采集状态机的返回状态 */
	typedef enum {
	    JHM_BUSY = 0,   /* 进行中或空闲，无新结果 */
	    JHM_DONE,       /* 本次测量完成，*temp_decic 为温度(0.1℃) */
	    JHM_ERROR       /* 本次测量失败(I2C 错误或超时) */
	} JHM_Status;

	/* 三路软件 I2C 引脚初始化(开漏+上拉)。调用前请先给 JHM1203 供电
	 * (POWER_1203 拉高)并等待其上电完成。 */
	void JH_init(void);

	/* 把三路 I2C 引脚释放为模拟输入。断 JHM1203 电源前必须调用：
	 * 否则引脚残留高电平会经已断电芯片的钳位二极管倒灌供电、漏电。 */
	void JH_deinit(void);

	/* 单路总线恢复：发 9 个 SCL 脉冲 + 一个 STOP，解掉从机把 SDA 拉死的
	 * 半吊子传输(上电/复位时序异常时可能出现)。ch 越界则忽略。 */
	void JH_bus_recover(uint8_t ch);

	/* 发起指定通道的一次温度采集（非阻塞，立即返回）。ch 取 0..JHM_CH_NUM-1 */
	void JHM_start(uint8_t ch);

	/* 推进指定通道的采集状态机；返回 JHM_DONE 时 *temp_decic 有效(单位 0.1℃) */
	JHM_Status JHM_process(uint8_t ch, int16_t *temp_decic);

	/* 三路并发采集一次：内部同时发起三路测量并轮流推进状态机，直到全部
	 * 结束或超时(timeout_ms)。
	 *   temp_decic[i] : 第 i 路温度(0.1℃)，仅当 valid[i] 为 1 时有效；
	 *   valid[i]      : 1=本次采集成功，0=失败(I2C 错误/超时/未接传感器)。
	 * 返回成功的通道数。三路并发的总耗时≈单路耗时(各芯片测量时间重叠)。 */
	uint8_t JHM_read_all(int16_t *temp_decic, uint8_t *valid, uint32_t timeout_ms);

#endif //end of "#ifndef __JHM1203_H"
