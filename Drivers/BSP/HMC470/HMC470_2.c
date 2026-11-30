#include "HMC470_2.h"

/**
 * @brief   HMC470_2 GPIO 初始化 (PB6/7/8/9/11)
 */
void HMC470_2_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio_init.Pin   = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8
                    | GPIO_PIN_9 | GPIO_PIN_11;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* HMC470 低电平有效，全部拉高 = 0dB */
    HAL_GPIO_WritePin(GPIOB,
        GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11,
        GPIO_PIN_SET);
}

/**
 * @brief   设置 HMC470_2 衰减值
 * @param   attenuation_db: 0~31 dB
 */
void HMC470_2_Set(uint8_t attenuation_db)
{
    if (attenuation_db > 31U)
    {
        attenuation_db = 31U;
    }

    /* 低电平有效：bit=1 → 输出低 → 启用该位衰减 */
    HMC2_1DB((attenuation_db & 0x01U) ? 0 : 1);
    HMC2_2DB((attenuation_db & 0x02U) ? 0 : 1);
    HMC2_4DB((attenuation_db & 0x04U) ? 0 : 1);
    HMC2_8DB((attenuation_db & 0x08U) ? 0 : 1);
    HMC2_16DB((attenuation_db & 0x10U) ? 0 : 1);
}

/**
 * @brief   设置 HMC470_2 衰减值 (float dB)
 * @param   attenuation_db: 0.0 ~ 31.0 dB
 */
void HMC470_2_Set_db(float attenuation_db)
{
    uint8_t value;

    if (attenuation_db < 0.0f)
    {
        attenuation_db = 0.0f;
    }
    else if (attenuation_db > 31.0f)
    {
        attenuation_db = 31.0f;
    }

    value = (uint8_t)(attenuation_db + 0.5f);
    HMC470_2_Set(value);
}
