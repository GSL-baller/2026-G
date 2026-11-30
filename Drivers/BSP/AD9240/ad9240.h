/**
 ****************************************************************************************************
 * @file        ad9240.h
 * @brief       AD9240 14-bit parallel ADC driver for STM32F407ZGT6
 *
 * AD9240 module       STM32F407ZGT6
 * D14 (LSB)           PG0
 * D13                 PG1
 * ...                 ...
 * D2                  PG12
 * D1 (MSB)            PG13
 * CLK                 PC6 (TIM8_CH1, about 4.941176 MHz)
 * OR                  PF14 (optional over-range input)
 *
 * The SSD1963 LCD uses PD/PE, PD7, PD11 and PB15, so the ADC and LCD pins
 * do not overlap. The LCD touch interface is not used.
 *
 * Module electrical notes:
 * 1. The module is powered from a clean +5 V supply.
 * 2. Its on-board 3.3 V regulator powers the AD9240 digital-output driver,
 *    therefore D1..D14 and OR may be connected directly to the STM32.
 * 3. The module input is 50 ohm and accepts approximately -5 V..+5 V
 *    (10 Vpp). The on-board attenuator and AD8132 provide the required
 *    differential drive and common-mode bias; do not add a 1.65 V ADC bias.
 * 4. The vendor STM32 examples drive CLK directly from a 3.3 V MCU. Keep CLK
 *    short and connect both module GND pins. If the clock is unstable, add a
 *    non-inverting AHCT clock buffer close to the module.
 ****************************************************************************************************
 */

#ifndef __AD9240_H
#define __AD9240_H

#include "stm32f4xx_hal.h"

#define AD9240_SAMPLE_COUNT         4096U

#define AD9240_BITS                 14U
#define AD9240_DATA_MASK            0x3FFFU
#define AD9240_MAX_CODE             AD9240_DATA_MASK
#define AD9240_CODE_COUNT           16384U

/*
 * TIM8 clock = 168 MHz, ARR = 33:
 * Fs = 168 MHz / (33 + 1) = 4.9411764706 MHz.
 */
#define AD9240_SAMPLE_RATE_HZ       4941176.4706f

/*
 * The module's SMA input range is approximately -5 V..+5 V (10 Vpp).
 * Because of the on-board inverting signal path, code 0 is near +5 V,
 * code 8192 is near 0 V, and code 16383 is near -5 V.
 */
#define AD9240_FULL_SCALE_MV        10000.0f
#define AD9240_HALF_SCALE_MV        5000.0f
#define AD9240_ZERO_CODE            8192U

extern uint16_t g_ad9240_samples[AD9240_SAMPLE_COUNT];
extern volatile uint8_t g_ad9240_capture_state;

void AD9240_Init(void);
void AD9240_CaptureStart(void);
void AD9240_CaptureStop(void);
void AD9240_ClockStart(void);
void AD9240_ClockStop(void);
uint8_t AD9240_IsOverRange(void);
float AD9240_CodeToMilliVolts(uint16_t code);
float AD9240_CodeToVolts(uint16_t code);

#endif
