/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 上电缺省：三路电源开关全关(4G、电池分压、JHM1203)，LED 灭 */
  HAL_GPIO_WritePin(GPIOB, POWER_BAT_Pin|POWER_4G_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, LED1_Pin|POWER_1203_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : KEY1 (按下接地，用内部上拉) */
  GPIO_InitStruct.Pin = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : POWER_BAT(PB1) POWER_4G(PB2) */
  GPIO_InitStruct.Pin = POWER_BAT_Pin|POWER_4G_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : LED1(PA11) POWER_1203(PA12) */
  GPIO_InitStruct.Pin = LED1_Pin|POWER_1203_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 未使用的引脚统一配置为模拟输入，消除 STOP 模式下浮空数字输入的穿透漏电。
   * 已用引脚不在此列：
   *   PA2/PA3(USART2) PA11(LED1) PA12(POWER_1203)
   *   PB0(ADC_IN8) PB1(POWER_BAT) PB2(POWER_4G)
   *   PB6/PB7、PB10/PB11、PB12/PB13(三路 JHM1203 软件 I2C，由 JH_init 配置)
   *   PC13(KEY1) PC14/PC15(LSE)
   * PA0/PA1 虽标了 ADC-IN0/ADC-IN1 网络名，但原理图上未接任何器件，按未用处理。
   * PB8(4G D/P) 因 R5 未贴而断开，同样按未用处理；若补焊 R5 并启用
   * RPD_4G_DP_FITTED，MX_GPIO_4G_Init 会把它重新配成推挽输出(后配置生效)。
   * SWD 调试口 PA13/PA14 保留默认状态以便现场调试。 */
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5
                      | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9
                      | GPIO_PIN_10 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8
                      | GPIO_PIN_9 | GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* 未使用 HSE，PH0/PH1 置模拟输入。 */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  HAL_GPIO_Init(GPIOH, &GPIO_InitStruct);

}

/* 电池电压检测支路开关(PB1)：拉高才接通 R11/R13 分压，测完立刻拉低，
 * 否则分压电阻会持续消耗电池电流。 */
void MX_GPIO_BAT_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, POWER_BAT_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = POWER_BAT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* 4G 模块电源开关(PB2)。D/P(PB8) 仅在补焊 R5 且 RPD_4G_DP_FITTED=1 时配置，
 * 否则保持模拟输入(该脚在本板上悬空，配成推挽输出没有意义还会多耗电)。 */
void MX_GPIO_4G_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, POWER_4G_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = POWER_4G_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

#if RPD_4G_DP_FITTED
  HAL_GPIO_WritePin(POWER_4G_DP_GPIO_Port, POWER_4G_DP_Pin, POWER_4G_DP_SLEEP_LEVEL);
  GPIO_InitStruct.Pin = POWER_4G_DP_Pin;
  HAL_GPIO_Init(POWER_4G_DP_GPIO_Port, &GPIO_InitStruct);
#endif
}

/* 三片 JHM1203 的供电脚(PA12)与 LED(PA11)。JHM1203 由 IO 直接供电，
 * 拉高供电、拉低断电；断电前务必先调 JH_deinit() 释放三路 I2C 引脚。 */
void MX_GPIO_JH_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, LED1_Pin|POWER_1203_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = LED1_Pin|POWER_1203_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
