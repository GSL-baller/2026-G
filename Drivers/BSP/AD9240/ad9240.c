/**
 ****************************************************************************************************
 * @file        ad9240.c
 * @brief       AD9240 module 14-bit parallel acquisition using TIM8 and DMA
 *
 * TIM8_CH1 on PC6 supplies the AD9240 sampling clock. TIM8_CH4 has no output
 * pin; its compare event occurs after the rising clock edge and requests a
 * DMA read of GPIOG->IDR. This leaves enough time for the AD9240 data outputs
 * to settle before they are latched into memory.
 *
 * Module bit order:
 *   D14 (LSB) -> PG0, D13 -> PG1, ... D2 -> PG12, D1 (MSB) -> PG13.
 ****************************************************************************************************
 */

#include "./BSP/AD9240/ad9240.h"

#define AD9240_DATA_PORT             GPIOG
#define AD9240_DATA_PINS             ((uint16_t)0x3FFFU)

#define AD9240_OTR_PORT              GPIOF
#define AD9240_OTR_PIN               GPIO_PIN_14

#define AD9240_CLK_PORT              GPIOC
#define AD9240_CLK_PIN               GPIO_PIN_6
#define AD9240_CLK_AF                GPIO_AF3_TIM8
#define AD9240_CLK_TIM               TIM8
#define AD9240_CLK_CHANNEL           TIM_CHANNEL_1

#define AD9240_TIMER_PERIOD          33U
#define AD9240_CLOCK_HIGH_TICKS      17U
#define AD9240_DATA_LATCH_TICK       17U

#define AD9240_DMA_STREAM            DMA2_Stream7
#define AD9240_DMA_CHANNEL           DMA_CHANNEL_7
#define AD9240_DMA_IRQn              DMA2_Stream7_IRQn

TIM_HandleTypeDef g_ad9240_tim8;
DMA_HandleTypeDef g_ad9240_dma;

uint16_t g_ad9240_samples[AD9240_SAMPLE_COUNT] = {0};
volatile uint8_t g_ad9240_capture_state = 0U;

static void ad9240_dma_complete(DMA_HandleTypeDef *hdma);
static void ad9240_dma_error(DMA_HandleTypeDef *hdma);

static void ad9240_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /*
     * The module labels the ADC bits D1..D14:
     * D14 (LSB) is wired to PG0 and D1 (MSB) is wired to PG13.
     * This makes GPIOG->IDR[13:0] a directly usable 14-bit ADC code.
     */
    gpio.Pin = AD9240_DATA_PINS;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(AD9240_DATA_PORT, &gpio);

    /* Optional over-range output. */
    gpio.Pin = AD9240_OTR_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(AD9240_OTR_PORT, &gpio);

    /* Sampling clock output: TIM8_CH1 on PC6. */
    gpio.Pin = AD9240_CLK_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = AD9240_CLK_AF;
    HAL_GPIO_Init(AD9240_CLK_PORT, &gpio);
}

static HAL_StatusTypeDef ad9240_timer_init(void)
{
    TIM_OC_InitTypeDef clock_pwm = {0};
    TIM_OC_InitTypeDef data_latch = {0};

    __HAL_RCC_TIM8_CLK_ENABLE();

    g_ad9240_tim8.Instance = AD9240_CLK_TIM;
    g_ad9240_tim8.Init.Prescaler = 0U;
    g_ad9240_tim8.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_ad9240_tim8.Init.Period = AD9240_TIMER_PERIOD;
    g_ad9240_tim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_ad9240_tim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&g_ad9240_tim8) != HAL_OK)
    {
        return HAL_ERROR;
    }

    clock_pwm.OCMode = TIM_OCMODE_PWM1;
    clock_pwm.Pulse = AD9240_CLOCK_HIGH_TICKS;
    clock_pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    clock_pwm.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&g_ad9240_tim8,
                                  &clock_pwm,
                                  AD9240_CLK_CHANNEL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /*
     * CH4 is used only as an internal DMA trigger. At 168 MHz, tick 17 is
     * about 101 ns after the ADC clock rising edge (the falling edge of the
     * generated clock), so the parallel data bus is already stable.
     */
    data_latch.OCMode = TIM_OCMODE_TIMING;
    data_latch.Pulse = AD9240_DATA_LATCH_TICK;
    data_latch.OCPolarity = TIM_OCPOLARITY_HIGH;
    data_latch.OCFastMode = TIM_OCFAST_DISABLE;

    return HAL_TIM_OC_ConfigChannel(&g_ad9240_tim8,
                                    &data_latch,
                                    TIM_CHANNEL_4);
}

static HAL_StatusTypeDef ad9240_dma_init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();

    g_ad9240_dma.Instance = AD9240_DMA_STREAM;
    g_ad9240_dma.Init.Channel = AD9240_DMA_CHANNEL;
    g_ad9240_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    g_ad9240_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    g_ad9240_dma.Init.MemInc = DMA_MINC_ENABLE;
    g_ad9240_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    g_ad9240_dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    g_ad9240_dma.Init.Mode = DMA_NORMAL;
    g_ad9240_dma.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    g_ad9240_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(&g_ad9240_dma) != HAL_OK)
    {
        return HAL_ERROR;
    }

    g_ad9240_dma.XferCpltCallback = ad9240_dma_complete;
    g_ad9240_dma.XferErrorCallback = ad9240_dma_error;

    HAL_NVIC_SetPriority(AD9240_DMA_IRQn, 2U, 1U);
    HAL_NVIC_EnableIRQ(AD9240_DMA_IRQn);

    return HAL_OK;
}

void AD9240_Init(void)
{
    g_ad9240_capture_state = 0U;

    ad9240_gpio_init();

    if ((ad9240_timer_init() != HAL_OK) ||
        (ad9240_dma_init() != HAL_OK))
    {
        g_ad9240_capture_state = 2U;
        return;
    }

    /*
     * Keep the ADC clock running continuously. This keeps the converter
     * pipeline valid between acquisition blocks.
     */
    AD9240_ClockStart();
}

void AD9240_CaptureStart(void)
{
    __HAL_TIM_DISABLE_DMA(&g_ad9240_tim8, TIM_DMA_CC4);
    HAL_DMA_Abort(&g_ad9240_dma);

    g_ad9240_capture_state = 0U;

    if (HAL_DMA_Start_IT(&g_ad9240_dma,
                         (uint32_t)&AD9240_DATA_PORT->IDR,
                         (uint32_t)g_ad9240_samples,
                         AD9240_SAMPLE_COUNT) != HAL_OK)
    {
        g_ad9240_capture_state = 2U;
        return;
    }

    __HAL_TIM_CLEAR_FLAG(&g_ad9240_tim8, TIM_FLAG_CC4);
    __HAL_TIM_ENABLE_DMA(&g_ad9240_tim8, TIM_DMA_CC4);
}

void AD9240_CaptureStop(void)
{
    __HAL_TIM_DISABLE_DMA(&g_ad9240_tim8, TIM_DMA_CC4);
    HAL_DMA_Abort(&g_ad9240_dma);
}

void AD9240_ClockStart(void)
{
    __HAL_TIM_SET_COUNTER(&g_ad9240_tim8, 0U);
    HAL_TIM_OC_Start(&g_ad9240_tim8, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&g_ad9240_tim8, AD9240_CLK_CHANNEL);
}

void AD9240_ClockStop(void)
{
    AD9240_CaptureStop();
    HAL_TIM_PWM_Stop(&g_ad9240_tim8, AD9240_CLK_CHANNEL);
    HAL_TIM_OC_Stop(&g_ad9240_tim8, TIM_CHANNEL_4);
}

uint8_t AD9240_IsOverRange(void)
{
    return (HAL_GPIO_ReadPin(AD9240_OTR_PORT, AD9240_OTR_PIN) ==
            GPIO_PIN_SET) ? 1U : 0U;
}

float AD9240_CodeToMilliVolts(uint16_t code)
{
    code &= AD9240_DATA_MASK;

    /*
     * Vendor module transfer function at the SMA input:
     * Vin(mV) = 5000 - code * 10000 / 16384.
     * The negative slope is caused by the on-board analog signal path.
     */
    return AD9240_HALF_SCALE_MV -
           (((float)code * AD9240_FULL_SCALE_MV) /
            (float)AD9240_CODE_COUNT);
}

float AD9240_CodeToVolts(uint16_t code)
{
    return AD9240_CodeToMilliVolts(code) * 0.001f;
}

static void ad9240_dma_complete(DMA_HandleTypeDef *hdma)
{
    uint32_t index;

    if (hdma != &g_ad9240_dma)
    {
        return;
    }

    __HAL_TIM_DISABLE_DMA(&g_ad9240_tim8, TIM_DMA_CC4);

    /* GPIOG is read as 16 bits; retain the module's D14..D1 data bits. */
    for (index = 0U; index < AD9240_SAMPLE_COUNT; index++)
    {
        g_ad9240_samples[index] &= AD9240_DATA_MASK;
    }

    g_ad9240_capture_state = 1U;
}

static void ad9240_dma_error(DMA_HandleTypeDef *hdma)
{
    if (hdma == &g_ad9240_dma)
    {
        __HAL_TIM_DISABLE_DMA(&g_ad9240_tim8, TIM_DMA_CC4);
        g_ad9240_capture_state = 2U;
    }
}

void DMA2_Stream7_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&g_ad9240_dma);
}
