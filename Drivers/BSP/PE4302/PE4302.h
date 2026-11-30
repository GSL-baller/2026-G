#ifndef __PE4302_H
#define __PE4302_H

#include "./SYSTEM/sys/sys.h"

/* ── PE4302 引脚 (STM32F407 HAL) ── */
#define PE4302_LE_PORT      GPIOC
#define PE4302_LE_PIN       GPIO_PIN_9
#define PE4302_CLK_PORT     GPIOC
#define PE4302_CLK_PIN      GPIO_PIN_10
#define PE4302_DAT_PORT     GPIOC
#define PE4302_DAT_PIN      GPIO_PIN_11

/* ── 引脚控制宏 ── */
#define PE_LE(x)    HAL_GPIO_WritePin(PE4302_LE_PORT,  PE4302_LE_PIN,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define PE_CLK(x)   HAL_GPIO_WritePin(PE4302_CLK_PORT, PE4302_CLK_PIN, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define PE_DAT(x)   HAL_GPIO_WritePin(PE4302_DAT_PORT, PE4302_DAT_PIN, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

void PE4302_GPIO_Init(void);
void PE4302_Set(uint8_t db);            /* 0~63, 对应衰减 0~31.5dB */
void PE4302_Set_db(float db);           /* 0~31.5dB */

#endif
