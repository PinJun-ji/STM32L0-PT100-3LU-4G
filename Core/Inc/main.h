/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32l0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);
void SystemClock_Config(void);
/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* ---- 引脚定义(对应原理图 3路温度-Sheet1) ----
 * PC13  KEY1        按键(按下为低，需内部上拉)
 * PA2   USART2_TX   -> 4G 模块 RX(经 Q7 电平转换)
 * PA3   USART2_RX   <- 4G 模块 TX(经 Q6 电平转换)
 * PA11  LED1        高电平点亮
 * PA12  POWER_1203  三片 JHM1203 由此 IO 直接供电，高=供电
 * PB0   ADC_IN8     电池电压检测(R11/R13 = 10k/10k 二分压)
 * PB1   POWER_BAT   ON/OFF-VBAT，高=接通分压支路(Q5->Q4)
 * PB2   POWER_4G    ON/OFF-4G，高=给 4G 模块供电(Q3->Q2)
 * PB8   WAKEUP      -> 4G 模块 D/P。注意 R5 原理图标注 NC(未贴)，
 *                      本板该通路默认断开，见下面 RPD_4G_DP_FITTED 说明
 * PB6/PB7    JHM1203 #1 (U5, CN2) SCL/SDA
 * PB10/PB11  JHM1203 #2 (U7, CN4) SCL/SDA
 * PB13/PB12  JHM1203 #3 (U8, CN6) SCL/SDA
 * PA0/PA1    ADC-IN0/ADC-IN1，原理图上只标了网络名、未接任何器件，
 *            本工程按未使用处理(置模拟输入)
 */
#define KEY1_Pin GPIO_PIN_13
#define KEY1_GPIO_Port GPIOC
#define POWER_BAT_Pin GPIO_PIN_1
#define POWER_BAT_GPIO_Port GPIOB
#define POWER_4G_Pin GPIO_PIN_2
#define POWER_4G_GPIO_Port GPIOB
#define LED1_Pin GPIO_PIN_11
#define LED1_GPIO_Port GPIOA
#define POWER_1203_Pin GPIO_PIN_12
#define POWER_1203_GPIO_Port GPIOA

/* 4G 模块 D/P(DTR 睡眠/唤醒控制)脚 = PB8。
 * 本板 PB8 与模块 D/P 之间的 R5 在原理图上标注为 NC(不贴)，即该通路默认
 * 断开，靠 D/P 让模块进慢时钟睡眠的省电路线在本板上不可用。因此本工程
 * 默认走"每轮给 4G 模块上下电"的省电路线(POWER_4G/PB2 控制)。
 * 若现场补焊了 R5，把 RPD_4G_DP_FITTED 改成 1 即可启用 D/P 睡眠路线
 * (同时需把 at_analysis.h 的 RPD_4G_SLEEP_ENABLE 置 1)。
 * 极性取决于 PB8 -> 模块 D/P 之间是否有反相电路，下面按"低=休眠、高=唤醒"
 * 的原始约定；若补焊后实测电流不降，把两个电平宏对调再试即可。 */
#define RPD_4G_DP_FITTED         1
#define POWER_4G_DP_Pin GPIO_PIN_8
#define POWER_4G_DP_GPIO_Port GPIOB
#define POWER_4G_DP_SLEEP_LEVEL  GPIO_PIN_RESET  /* 进入休眠时 D/P 电平 */
#define POWER_4G_DP_WAKE_LEVEL   GPIO_PIN_SET    /* 唤醒/工作时 D/P 电平 */

/* USER CODE BEGIN Private defines */

/* 电池低压阈值(单位 0.01V，即 3.00V)。低于此值仍会上报，仅作日志提示。 */
#define BAT_LOW_VOLTAGE     (300)

/* PT100 前端量程：JHM1203 把电桥归一化比值 0.1~0.9 线性映射到
 * [TEMPRETURE_L, TEMPRETURE_H]℃。此处优先于 JHM1203.h 中的默认值生效，
 * 必须与硬件电桥(R18~R23 等 1.5k/4.7k 0.1% 分压网络)的实际量程一致。 */
#define TEMPRETURE_L        (-50)
#define TEMPRETURE_H        (200)
/* 整机温度修正值(℃)，三路共用；需要分路修正时改成数组另行标定 */
#define TEMPRETURE_ADJ      (0)

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
