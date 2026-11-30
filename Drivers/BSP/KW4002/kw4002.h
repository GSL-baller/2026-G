#ifndef __KW4002_H
#define __KW4002_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

// ========== 寄存器地址定义 ==========
#define R_Address   0x000000
#define N_Address   0x000001
#define F_Address   0x000002
#define I_Address   0x000003

#define Pre_R       0x000000   // X000,0000,DAT(14),00
#define Pre_N       0x000000   // XX0,DAT(13),XXXXXX,01

// ========== 引脚映射（请根据实际连接修改）==========
// 默认使用 PC13(SCK), PC14(SDI), PC15(SEN)
#define PLL_SCK_PORT    GPIOC
#define PLL_SCK_PIN     GPIO_PIN_7

#define PLL_SDI_PORT    GPIOC
#define PLL_SDI_PIN     GPIO_PIN_8

#define PLL_SEN_PORT    GPIOC
#define PLL_SEN_PIN     GPIO_PIN_9

// ========== 宏定义操作（HAL风格）==========
#define PLL_SCK_H()   HAL_GPIO_WritePin(PLL_SCK_PORT, PLL_SCK_PIN, GPIO_PIN_SET)
#define PLL_SCK_L()   HAL_GPIO_WritePin(PLL_SCK_PORT, PLL_SCK_PIN, GPIO_PIN_RESET)

#define PLL_SDI_H()   HAL_GPIO_WritePin(PLL_SDI_PORT, PLL_SDI_PIN, GPIO_PIN_SET)
#define PLL_SDI_L()   HAL_GPIO_WritePin(PLL_SDI_PORT, PLL_SDI_PIN, GPIO_PIN_RESET)

#define PLL_SEN_H()   HAL_GPIO_WritePin(PLL_SEN_PORT, PLL_SEN_PIN, GPIO_PIN_SET)
#define PLL_SEN_L()   HAL_GPIO_WritePin(PLL_SEN_PORT, PLL_SEN_PIN, GPIO_PIN_RESET)

// ========== 外部变量声明（原代码中已有）==========
extern long int functionReg0x02R;
extern long int initReg0x03R;
extern long int functionReg0x02N;
extern long int initReg0x03N;
extern long int Reg0x02_LEDON;
extern long int Reg0x02_LEDOFF;

// ========== 函数声明 ==========
void Delay(unsigned int z);
void DelayMs(void);
void InitADF4002(void);
void SendDataPll(unsigned long int Data);
void RDivideTest(uint16_t RData);
void NDivideTest(uint16_t NData);

#endif
