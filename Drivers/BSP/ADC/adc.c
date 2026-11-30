#include "adc.h"

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc;
TIM_HandleTypeDef htim3;

uint16_t ADC_SourceData[SAMPLS_NUM] = {0};
volatile uint8_t adc_finish_fg = 0U;

static void ADC_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void ADC_TIM3_Init(void)
{
    TIM_MasterConfigTypeDef master = {0};

    __HAL_RCC_TIM3_CLK_ENABLE();

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0U;
    htim3.Init.Period = 81U; /* 84 MHz / 82 = 1.024390 MHz */
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim3);

    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim3, &master);
}

static void ADC_DMA_Init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_adc.Instance = DMA2_Stream4;
    hdma_adc.Init.Channel = DMA_CHANNEL_0;
    hdma_adc.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc.Init.Mode = DMA_NORMAL;
    hdma_adc.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_adc.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_adc);

    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc);

    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 2U, 1U);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
}

static void ADC_Init(void)
{
    ADC_ChannelConfTypeDef ch = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCKPRESCALER_PCLK_DIV4; /* 21 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1U;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion = 0U;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    HAL_ADC_Init(&hadc1);

    ch.Channel = ADC_CHANNEL_8;          /* PB0 */
    ch.Rank = 1U;
    ch.SamplingTime = ADC_SAMPLETIME_3CYCLES;
    ch.Offset = 0U;
    HAL_ADC_ConfigChannel(&hadc1, &ch);
}

void Adc_Init(void)
{
    ADC_GPIO_Init();
    ADC_TIM3_Init();
    ADC_DMA_Init();
    ADC_Init();
    adc_finish_fg = 0U;
}

void ADC_CaptureStart(void)
{
    HAL_TIM_Base_Stop(&htim3);
    HAL_ADC_Stop_DMA(&hadc1);

    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC | ADC_FLAG_OVR);

    adc_finish_fg = 0U;

    if (HAL_ADC_Start_DMA(&hadc1,
                          (uint32_t *)ADC_SourceData,
                          SAMPLS_NUM) == HAL_OK)
    {
        if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
        {
            HAL_ADC_Stop_DMA(&hadc1);
            adc_finish_fg = 2U;
        }
    }
    else
    {
        adc_finish_fg = 2U;
    }
}

void ADC_CaptureStop(void)
{
    HAL_TIM_Base_Stop(&htim3);
    HAL_ADC_Stop_DMA(&hadc1);
}

void ADC_CaptureRecover(void)
{
    /*
     * Fault-only recovery path. Normal acquisition never enters here.
     * Rebuild ADC1, DMA2 Stream4 and TIM3 after repeated start/timeout
     * failures instead of endlessly retrying a stale HAL peripheral state.
     */
    HAL_TIM_Base_Stop(&htim3);
    HAL_ADC_Stop_DMA(&hadc1);
    HAL_NVIC_DisableIRQ(DMA2_Stream4_IRQn);
    HAL_DMA_Abort(&hdma_adc);

    HAL_ADC_DeInit(&hadc1);
    HAL_DMA_DeInit(&hdma_adc);
    HAL_TIM_Base_DeInit(&htim3);

    adc_finish_fg = 0U;

    ADC_GPIO_Init();
    ADC_TIM3_Init();
    ADC_DMA_Init();
    ADC_Init();
}

void ADC_TIM3_Start(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    HAL_TIM_Base_Start(&htim3);
}

void DMA2_Stream4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        HAL_TIM_Base_Stop(&htim3);
        adc_finish_fg = 1U;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        HAL_TIM_Base_Stop(&htim3);
        adc_finish_fg = 2U;
    }
}
