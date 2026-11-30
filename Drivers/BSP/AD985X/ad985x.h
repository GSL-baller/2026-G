#ifndef __AD985x_H
#define __AD985x_H	 

#include "stm32f4xx_hal.h"
#include <stdint.h>

// 芯片型号
#define AD9851 			1
#define AD9850			0

// 加载模式
#define PARALLEL		0   // 并口
#define SERIAL			1   // 串口

// 倍频控制
#define AD985x_FD_0    			0   // 不倍频
#define AD985x_FD_6   			1   // 使能6倍频

// 参考时钟频率 (Hz)
#define AD9850_CLK		125000000UL
#define AD9851_CLK		180000000UL

// 频率转换系数: 2^32 / 系统时钟
#define AD9850_f_Num   34.359738368f
#define AD9851_f_Num   23.860929422f

// ========== 引脚映射区（请根据实际硬件连接修改）==========
// 并行数据端口: PA0~PA7
#define AD985x_DATA_PORT	GPIOA
#define AD985x_DATA_PIN		(GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|\
                             GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7)

// 控制引脚 (可根据实际修改)
#define AD985x_RST_PORT		GPIOB
#define AD985x_RST_PIN		GPIO_PIN_14

#define AD985x_CLK_PORT		GPIOB
#define AD985x_CLK_PIN		GPIO_PIN_13

#define AD985x_FQ_PORT		GPIOB
#define AD985x_FQ_PIN		GPIO_PIN_12

// 串行数据引脚 (仅串行模式使用)
#define AD985x_DATA_BIT_PORT	GPIOA
#define AD985x_DATA_BIT_PIN		GPIO_PIN_7

// 固定电平引脚 (D0, D1, D2 用于串行模式配置)
#define D0_PORT		GPIOA
#define D0_PIN		GPIO_PIN_0
#define D1_PORT		GPIOA
#define D1_PIN		GPIO_PIN_1
#define D2_PORT		GPIOA
#define D2_PIN		GPIO_PIN_2
// ========================================================

// 并行数据快速写入宏 (直接操作 BSRR 寄存器)
#define AD985x_DataBus(value)  do{ \
    (AD985x_DATA_PORT)->BSRR = ((~(value)) & 0x000000FF) << 16 | ((value) & 0x000000FF); \
}while(0)

// 控制引脚操作宏 (HAL风格)
#define AD985x_rst_H()   HAL_GPIO_WritePin(AD985x_RST_PORT, AD985x_RST_PIN, GPIO_PIN_SET)
#define AD985x_rst_L()   HAL_GPIO_WritePin(AD985x_RST_PORT, AD985x_RST_PIN, GPIO_PIN_RESET)
#define AD985x_clk_H()   HAL_GPIO_WritePin(AD985x_CLK_PORT, AD985x_CLK_PIN, GPIO_PIN_SET)
#define AD985x_clk_L()   HAL_GPIO_WritePin(AD985x_CLK_PORT, AD985x_CLK_PIN, GPIO_PIN_RESET)
#define AD985x_fq_H()    HAL_GPIO_WritePin(AD985x_FQ_PORT, AD985x_FQ_PIN, GPIO_PIN_SET)
#define AD985x_fq_L()    HAL_GPIO_WritePin(AD985x_FQ_PORT, AD985x_FQ_PIN, GPIO_PIN_RESET)

// 串行数据位操作
#define AD985x_bit_data_H() HAL_GPIO_WritePin(AD985x_DATA_BIT_PORT, AD985x_DATA_BIT_PIN, GPIO_PIN_SET)
#define AD985x_bit_data_L() HAL_GPIO_WritePin(AD985x_DATA_BIT_PORT, AD985x_DATA_BIT_PIN, GPIO_PIN_RESET)

// 固定电平 (串行模式)
#define D0_H() HAL_GPIO_WritePin(D0_PORT, D0_PIN, GPIO_PIN_SET)
#define D0_L() HAL_GPIO_WritePin(D0_PORT, D0_PIN, GPIO_PIN_RESET)
#define D1_H() HAL_GPIO_WritePin(D1_PORT, D1_PIN, GPIO_PIN_SET)
#define D1_L() HAL_GPIO_WritePin(D1_PORT, D1_PIN, GPIO_PIN_RESET)
#define D2_H() HAL_GPIO_WritePin(D2_PORT, D2_PIN, GPIO_PIN_SET)
#define D2_L() HAL_GPIO_WritePin(D2_PORT, D2_PIN, GPIO_PIN_RESET)

// 外部变量
extern uint8_t AD985x_FD;      // 倍频标志
extern uint8_t AD985x;         // 当前芯片型号
extern uint8_t LOAD_MODE;      // 加载模式: PARALLEL / SERIAL

// 函数声明
void AD985x_IO_Init(void);
void AD985x_Init(uint8_t cm, uint8_t sp);

void AD985x_reset_parallel(void);
void AD985x_reset_serial(void);

uint32_t Convert_Freq(double Real_f);

void AD985x_wr_parrel(double fre, uint8_t phase, uint8_t mul);
void AD985x_wr_serial(double fre, uint8_t phase, uint8_t mul);
void AD985x_SetFre_Phase(double fre, uint8_t phase);

#endif
