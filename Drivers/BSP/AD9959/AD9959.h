#ifndef __AD9959_H
#define __AD9959_H

#include "./SYSTEM/sys/sys.h"
#include "stdint.h"

/* ── AD9959 引脚定义 (STM32F407 HAL) ── */

#define AD9959_CS_PORT          GPIOA
#define AD9959_CS_PIN           GPIO_PIN_6

#define AD9959_SCLK_PORT        GPIOB
#define AD9959_SCLK_PIN         GPIO_PIN_1

#define AD9959_UPDATE_PORT      GPIOB
#define AD9959_UPDATE_PIN       GPIO_PIN_0

#define AD9959_PS0_PORT         GPIOA
#define AD9959_PS0_PIN          GPIO_PIN_7

#define AD9959_PS1_PORT         GPIOB
#define AD9959_PS1_PIN          GPIO_PIN_12

#define AD9959_PS2_PORT         GPIOB
#define AD9959_PS2_PIN          GPIO_PIN_10

#define AD9959_PS3_PORT         GPIOC
#define AD9959_PS3_PIN          GPIO_PIN_0

#define AD9959_SDIO0_PORT       GPIOC
#define AD9959_SDIO0_PIN        GPIO_PIN_5

#define AD9959_SDIO1_PORT       GPIOC
#define AD9959_SDIO1_PIN        GPIO_PIN_4

#define AD9959_SDIO2_PORT       GPIOB
#define AD9959_SDIO2_PIN        GPIO_PIN_13

#define AD9959_SDIO3_PORT       GPIOC
#define AD9959_SDIO3_PIN        GPIO_PIN_8

#define AD9959_PWR_PORT         GPIOA
#define AD9959_PWR_PIN          GPIO_PIN_11

#define AD9959_RST_PORT         GPIOA
#define AD9959_RST_PIN          GPIO_PIN_12

/* ── 引脚控制宏 ── */
#define AD9959_CS(x)      HAL_GPIO_WritePin(AD9959_CS_PORT,     AD9959_CS_PIN,     (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_SCLK(x)    HAL_GPIO_WritePin(AD9959_SCLK_PORT,   AD9959_SCLK_PIN,   (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_UPDATE(x)  HAL_GPIO_WritePin(AD9959_UPDATE_PORT, AD9959_UPDATE_PIN, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_PS0(x)     HAL_GPIO_WritePin(AD9959_PS0_PORT,    AD9959_PS0_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_PS1(x)     HAL_GPIO_WritePin(AD9959_PS1_PORT,    AD9959_PS1_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_PS2(x)     HAL_GPIO_WritePin(AD9959_PS2_PORT,    AD9959_PS2_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_PS3(x)     HAL_GPIO_WritePin(AD9959_PS3_PORT,    AD9959_PS3_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_SDIO0(x)   HAL_GPIO_WritePin(AD9959_SDIO0_PORT,  AD9959_SDIO0_PIN,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_SDIO1(x)   HAL_GPIO_WritePin(AD9959_SDIO1_PORT,  AD9959_SDIO1_PIN,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_SDIO2(x)   HAL_GPIO_WritePin(AD9959_SDIO2_PORT,  AD9959_SDIO2_PIN,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_SDIO3(x)   HAL_GPIO_WritePin(AD9959_SDIO3_PORT,  AD9959_SDIO3_PIN,  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_PWR(x)     HAL_GPIO_WritePin(AD9959_PWR_PORT,    AD9959_PWR_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define AD9959_RST(x)     HAL_GPIO_WritePin(AD9959_RST_PORT,    AD9959_RST_PIN,    (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

/* ── 寄存器地址定义 ── */
#define CSR_ADD   0x00   /* CSR 通道选择寄存器 */
#define FR1_ADD   0x01   /* FR1 功能寄存器1 */
#define FR2_ADD   0x02   /* FR2 功能寄存器2 */
#define CFR_ADD   0x03   /* CFR 通道功能寄存器 */

#define CFTW0_ADD 0x04   /* CTW0 通道频率转换字寄存器 */
#define CPOW0_ADD 0x05   /* CPW0 通道相位转换字寄存器 */
#define ACR_ADD   0x06   /* ACR  幅度控制寄存器 */

#define LSRR_ADD  0x07   /* LSR  线性扫描斜率寄存器 */
#define RDW_ADD   0x08   /* RDW  上升扫描增量寄存器 */
#define FDW_ADD   0x09   /* FDW  下降扫描增量寄存器 */

#define PROFILE_ADDR_BASE   0x0A   /* Profile 寄存器起始地址 */

/* ── CSR[7:4] 通道选择控制位 ── */
#define CH0 0x10
#define CH1 0x20
#define CH2 0x40
#define CH3 0x80

/* ── FR1[9:8] 调制电平选择位 ── */
#define LEVEL_MOD_2     0x00    /* 2电平调制 */
#define LEVEL_MOD_4     0x01    /* 4电平调制 */
#define LEVEL_MOD_8     0x02    /* 8电平调制 */
#define LEVEL_MOD_16    0x03    /* 16电平调制 */

/* ── CFR[23:22] 调制模式 / AFP 选择位 ── */
#define DISABLE_Mod     0x00    /* 无调制 */
#define ASK             0x40    /* 幅度键控 */
#define FSK             0x80    /* 频率键控 */
#define PSK             0xC0    /* 相位键控 */

/* ── CFR[14] 线性扫描使能 ── */
#define SWEEP_ENABLE    0x40    /* 使能 */
#define SWEEP_DISABLE   0x00    /* 禁用 */

/* ── API 函数声明 ── */

void AD9959_Init(void);
void AD9959_IO_Update(void);

void AD9959_WriteData(uint8_t RegisterAddress, uint8_t NumberofRegisters, uint8_t *RegisterData);
void AD9959_Write_CFTW0(uint32_t fre);
void AD9959_Write_ACR(uint16_t Ampli);
void AD9959_Write_CPOW0(uint16_t Phase);
void AD9959_Write_LSRR(uint8_t rsrr, uint8_t fsrr);
void AD9959_Write_RDW(uint32_t r_delta);
void AD9959_Write_FDW(uint32_t f_delta);
void AD9959_Write_Profile_Fre(uint8_t profile, uint32_t data);
void AD9959_Write_Profile_Ampli(uint8_t profile, uint16_t data);
void AD9959_Write_Profile_Phase(uint8_t profile, uint16_t data);

void AD9959_Set_Fre(uint8_t Channel, uint32_t Freq);
void AD9959_Set_Amp(uint8_t Channel, uint16_t Ampli);
void AD9959_Set_Phase(uint8_t Channel, uint16_t Phase);

void AD9959_Modulation_Init(uint8_t Channel, uint8_t Modulation, uint8_t Sweep_en, uint8_t Nlevel);
void AD9959_SetFSK(uint8_t Channel, uint32_t *data, uint16_t Phase);
void AD9959_SetASK(uint8_t Channel, uint16_t *data, uint32_t fre, uint16_t Phase);
void AD9959_SetPSK(uint8_t Channel, uint16_t *data, uint32_t Freq);
void AD9959_SetFre_Sweep(uint8_t Channel, uint32_t s_data, uint32_t e_data, uint32_t r_delta, uint32_t f_delta, uint8_t rsrr, uint8_t fsrr, uint16_t Ampli, uint16_t Phase);
void AD9959_SetAmp_Sweep(uint8_t Channel, uint32_t s_Ampli, uint16_t e_Ampli, uint32_t r_delta, uint32_t f_delta, uint8_t rsrr, uint8_t fsrr, uint32_t fre, uint16_t Phase);
void AD9959_SetPhase_Sweep(uint8_t Channel, uint16_t s_data, uint16_t e_data, uint16_t r_delta, uint16_t f_delta, uint8_t rsrr, uint8_t fsrr, uint32_t fre, uint16_t Ampli);

#endif
