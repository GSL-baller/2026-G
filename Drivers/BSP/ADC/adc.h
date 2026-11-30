#ifndef __ADC_H
#define __ADC_H

#include "stm32f4xx_hal.h"

#define SAMPLS_NUM            8192U
#define ADC_SAMPLE_RATE_HZ    1024390.2439f

extern uint16_t ADC_SourceData[SAMPLS_NUM];
extern volatile uint8_t adc_finish_fg;

void Adc_Init(void);
void ADC_CaptureStart(void);
void ADC_CaptureStop(void);
void ADC_CaptureRecover(void);
void ADC_TIM3_Start(void);

#endif
