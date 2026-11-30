#include "PE4302.h"
#include "./SYSTEM/delay/delay.h"

/**
 * @brief   PE4302 GPIO 初始化 (PC9=LE, PC10=CLK, PC11=DAT)
 */
void PE4302_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio_init.Pin   = GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &gpio_init);

    /* 初始拉高 */
    PE_LE(1);
    PE_CLK(1);
    PE_DAT(1);
}

/**
 * @brief   设置 PE4302 衰减值
 * @param   db: 0~63, 对应衰减 0~31.5dB (步进 0.5dB)
 */
void PE4302_Set(uint8_t db)
{
    uint8_t i;

    db &= 0x3FU;

    PE_CLK(0);
    delay_us(500);
    PE_LE(1);
    delay_us(500);

    for (i = 0; i < 6; i++)
    {
        PE_DAT((db >> 5) ? 1 : 0);
        delay_us(500);
        PE_CLK(1);
        delay_us(500);
        db = (db << 1) & 0x3FU;
        PE_CLK(0);
        delay_us(500);
    }

    PE_LE(0);
    delay_us(500);
    PE_DAT(0);
}

/**
 * @brief   设置 PE4302 衰减值 (dB 单位)
 * @param   db: 0.0 ~ 31.5 dB
 */
void PE4302_Set_db(float db)
{
    uint16_t temp;

    if (db < 0.0f) db = 0.0f;
    if (db > 31.5f) db = 31.5f;
    temp = (uint16_t)(db / 31.5f * 63.0f + 0.5f);
    PE4302_Set((uint8_t)temp);
}
