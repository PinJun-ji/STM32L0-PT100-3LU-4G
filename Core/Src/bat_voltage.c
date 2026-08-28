#include "adc.h"
#include "bat_voltage.h"
#include "debug_cfg.h"

#define BAT_SAMPLES 16U  /* 减少采样次数 */
#define ADC_WAIT_TIMEOUT_MS 100U

volatile uint16_t bat_ad[BAT_SAMPLES] = {0};
volatile uint8_t adc_convert_flag = 0;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_convert_flag = 1;
    }
}

void adc_init()
{
    HAL_ADCEx_Calibration_Start(&hadc, 0);
}

uint16_t get_bat_voltage()
{
    uint32_t bat_ad_sum = 0;
    uint16_t bat_voltage = 0;
    uint32_t start_tick;

    /* 确保ADC和DMA时钟已启用 */
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    
    adc_convert_flag = 0;
    HAL_ADC_Start_DMA(&hadc, (uint32_t *)bat_ad, BAT_SAMPLES);
    
    start_tick = HAL_GetTick();
    while (!adc_convert_flag)
    {
        if ((HAL_GetTick() - start_tick) > ADC_WAIT_TIMEOUT_MS)
        {
            HAL_ADC_Stop_DMA(&hadc);
            RPD_DEBUG_PRINTF("ADC timeout\r\n");
            return 0;
        }
    }

    HAL_ADC_Stop_DMA(&hadc);

    for (uint8_t i = 0; i < BAT_SAMPLES; i++)
    {
        bat_ad_sum += bat_ad[i];
    }
    /* 结果单位是 0.01V(厘伏 cV)，非 mV：满量程 bat_ad=4095 时本式输出 500(=5.00V)。
     * 上报帧电压字段与 Modbus 0x0002 均用此 cV 值，勿按 mV 解读(否则差 10 倍)。
     * 若要改成真 mV，须同步改 battery_level_from_voltage 阈值与平台缩放系数。 */
    bat_voltage = (uint16_t)((bat_ad_sum * 250U * 2U + (4095U * BAT_SAMPLES / 2U))
        / (4095U * BAT_SAMPLES));
    
    RPD_DEBUG_VPRINTF("bat: %u (0.01V)\r\n", bat_voltage);
    return bat_voltage;
}
