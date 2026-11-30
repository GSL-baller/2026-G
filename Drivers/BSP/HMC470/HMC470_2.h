#ifndef __HMC470_2_H
#define __HMC470_2_H

#include "./SYSTEM/sys/sys.h"

/*
 * HMC470 #2 并行控制引脚 (低电平有效):
 *   1 dB  → PB6
 *   2 dB  → PB7
 *   4 dB  → PB8
 *   8 dB  → PB9
 *  16 dB  → PB11
 *  Range: 0~31 dB (1 dB steps)
 */

#define HMC2_PORT           GPIOB
#define HMC2_PIN_1DB        GPIO_PIN_6
#define HMC2_PIN_2DB        GPIO_PIN_7
#define HMC2_PIN_4DB        GPIO_PIN_8
#define HMC2_PIN_8DB        GPIO_PIN_9
#define HMC2_PIN_16DB       GPIO_PIN_11

#define HMC2_1DB(x)   HAL_GPIO_WritePin(HMC2_PORT, HMC2_PIN_1DB,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HMC2_2DB(x)   HAL_GPIO_WritePin(HMC2_PORT, HMC2_PIN_2DB,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HMC2_4DB(x)   HAL_GPIO_WritePin(HMC2_PORT, HMC2_PIN_4DB,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HMC2_8DB(x)   HAL_GPIO_WritePin(HMC2_PORT, HMC2_PIN_8DB,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HMC2_16DB(x)  HAL_GPIO_WritePin(HMC2_PORT, HMC2_PIN_16DB, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

void HMC470_2_GPIO_Init(void);
void HMC470_2_Set(uint8_t attenuation_db);
void HMC470_2_Set_db(float attenuation_db);

#endif
