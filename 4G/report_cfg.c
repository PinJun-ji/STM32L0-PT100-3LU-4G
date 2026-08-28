#include "stm32l0xx_hal.h"
#include "report_cfg.h"

/* STM32L051 片内 DATA EEPROM(2KB)：0x08080000~0x080807FF。
 * 按字编程、硬件自动先擦后写、10 万次寿命，比擦 Flash 页更适合存单条配置。
 * 布局(8 字节)：word0 = 魔数(高16位) | 周期秒(低16位)，word1 = ~word0。
 * 反码校验可挡住"写到一半掉电"留下的半成品记录。 */
#define CFG_EEPROM_ADDR         0x08080000UL
#define CFG_MAGIC               0xA55A0000UL

uint16_t report_period_load(void)
{
    uint32_t w0 = *(volatile uint32_t *)CFG_EEPROM_ADDR;
    uint32_t w1 = *(volatile uint32_t *)(CFG_EEPROM_ADDR + 4U);

    if ((w0 & 0xFFFF0000UL) != CFG_MAGIC || w1 != ~w0)
    {
        return 0;
    }
    return (uint16_t)(w0 & 0xFFFFUL);
}

uint8_t report_period_save(uint16_t seconds)
{
    uint32_t w0 = CFG_MAGIC | seconds;
    HAL_StatusTypeDef st;

    if (report_period_load() == seconds)
    {
        return 1;   /* 值没变，省一次 EEPROM 写入寿命 */
    }

    HAL_FLASHEx_DATAEEPROM_Unlock();
    /* 先写反码字再写数据字：任一时刻掉电，load() 的校验都不会误判成功 */
    st = HAL_FLASHEx_DATAEEPROM_Erase(CFG_EEPROM_ADDR);
    if (st == HAL_OK)
    {
        st = HAL_FLASHEx_DATAEEPROM_Program(FLASH_TYPEPROGRAMDATA_WORD,
                                            CFG_EEPROM_ADDR + 4U, ~w0);
    }
    if (st == HAL_OK)
    {
        st = HAL_FLASHEx_DATAEEPROM_Program(FLASH_TYPEPROGRAMDATA_WORD,
                                            CFG_EEPROM_ADDR, w0);
    }
    HAL_FLASHEx_DATAEEPROM_Lock();

    return (st == HAL_OK) ? 1U : 0U;
}
