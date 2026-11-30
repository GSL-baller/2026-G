/************************************************************
 *                    AD9959 驱动 (STM32F407 HAL)
 *
 * 硬件连接:
 *   CS          --> PA6       SCLK        --> PB1
 *   UPDATE      --> PB0       SDIO0       --> PC5
 *   SDIO1       --> PC4       SDIO2       --> PB13
 *   SDIO3       --> PC8       PS0         --> PA7
 *   PS1         --> PB12      PS2         --> PB10
 *   PS3         --> PC0       PWR(PDC)    --> PA11
 *   RST         --> PA12
 *
 * 原版: 24高频赛题1.3 (STM32F103 SPL)
 * 移植: STM32F407 HAL
 **************************************************************/

#include "AD9959.h"
#include "./SYSTEM/delay/delay.h"

/* ── 默认寄存器值 ── */
/* FR1: VCO gain[23]=1, PLL[22:18]=10100(×20), Charge pump=75uA */
static uint8_t FR1_DATA[3] = {0xD0, 0x00, 0x00};
/* FR2: 双通道扫描 */
static uint8_t FR2_DATA[2] = {0x00, 0x00};
/* CFR: 通道功能寄存器默认值 */
static uint8_t CFR_DATA[3] = {0x00, 0x03, 0x02};

/* 频率因子 = 2^32 / 500MHz = 8.589934592 */
#define ACC_FRE_FACTOR  8.589934592

/* ── 内部函数 ── */
static void AD9959_Intserve(void);
static void AD9959_IntReset(void);

/**
 * @brief   AD9959 初始化
 * @param   无
 * @retval  无
 */
void AD9959_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    /* 使能 GPIO 时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* ── GPIOA: PA6(CS), PA7(PS0), PA11(PWR), PA12(RST) ── */
    gpio_init.Pin   = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_11 | GPIO_PIN_12;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* ── GPIOB: PB0(UPDATE), PB1(SCLK), PB10(PS2), PB12(PS1), PB13(SDIO2) ── */
    gpio_init.Pin   = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_10 | GPIO_PIN_12 | GPIO_PIN_13;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* ── GPIOC: PC0(PS3), PC4(SDIO1), PC5(SDIO0), PC8(SDIO3) ── */
    gpio_init.Pin   = GPIO_PIN_0 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOC, &gpio_init);

    AD9959_Intserve();      /* IO 默认电平初始化 */
    AD9959_IntReset();      /* 硬件复位 */

    /* 写入默认功能寄存器 */
    AD9959_WriteData(FR1_ADD, 3, FR1_DATA);
    AD9959_WriteData(FR2_ADD, 2, FR2_DATA);
}

/**
 * @brief   IO 默认电平初始化
 */
static void AD9959_Intserve(void)
{
    AD9959_PWR(0);
    AD9959_CS(1);
    AD9959_SCLK(0);
    AD9959_UPDATE(0);
    AD9959_PS0(0);
    AD9959_PS1(0);
    AD9959_PS2(0);
    AD9959_PS3(0);
    AD9959_SDIO0(0);
    AD9959_SDIO1(0);
    AD9959_SDIO2(0);
    AD9959_SDIO3(0);
}

/**
 * @brief   AD9959 硬件复位
 */
static void AD9959_IntReset(void)
{
    AD9959_RST(0);
    delay_us(10);
    AD9959_RST(1);
    delay_us(300);
    AD9959_RST(0);
}

/**
 * @brief   IO_UPDATE 脉冲（将缓冲寄存器数据打入工作寄存器）
 */
void AD9959_IO_Update(void)
{
    AD9959_UPDATE(0);
    delay_us(2);
    AD9959_UPDATE(1);
    delay_us(4);
    AD9959_UPDATE(0);
}

/**
 * @brief   模拟 SPI 写数据到 AD9959
 * @param   RegisterAddress  : 寄存器地址
 * @param   NumberofRegisters: 要写的字节数
 * @param   RegisterData     : 数据首地址
 */
void AD9959_WriteData(uint8_t RegisterAddress, uint8_t NumberofRegisters,
                      uint8_t *RegisterData)
{
    uint8_t control = RegisterAddress;
    uint8_t i, reg_idx;

    /* 写指令字节（寄存器地址） */
    AD9959_SCLK(0);
    AD9959_CS(0);
    for (i = 0; i < 8; i++)
    {
        AD9959_SCLK(0);
        AD9959_SDIO0((control & 0x80) ? 1 : 0);
        AD9959_SCLK(1);
        control <<= 1;
    }
    AD9959_SCLK(0);

    /* 写数据字节 */
    for (reg_idx = 0; reg_idx < NumberofRegisters; reg_idx++)
    {
        uint8_t value = RegisterData[reg_idx];
        for (i = 0; i < 8; i++)
        {
            AD9959_SCLK(0);
            AD9959_SDIO0((value & 0x80) ? 1 : 0);
            AD9959_SCLK(1);
            value <<= 1;
        }
        AD9959_SCLK(0);
    }
    AD9959_CS(1);
}

/* ───────────────────────────────────────────────────────
 *  单寄存器写入函数
 * ─────────────────────────────────────────────────────── */

/**
 * @brief   写 CFTW0 通道频率转换字
 * @param   fre: 频率值, 范围 0 ~ 200 000 000 Hz
 */
void AD9959_Write_CFTW0(uint32_t fre)
{
    uint8_t data[4];
    uint32_t temp = (uint32_t)((double)fre * ACC_FRE_FACTOR);
    data[3] = (uint8_t)temp;
    data[2] = (uint8_t)(temp >> 8);
    data[1] = (uint8_t)(temp >> 16);
    data[0] = (uint8_t)(temp >> 24);
    AD9959_WriteData(CFTW0_ADD, 4, data);
}

/**
 * @brief   写 ACR 幅度控制寄存器
 * @param   Ampli: 幅度值, 范围 0 ~ 1023
 */
void AD9959_Write_ACR(uint16_t Ampli)
{
    uint8_t data[3] = {0x00, 0x00, 0x00};
    uint32_t temp = (uint32_t)Ampli | 0x1000U;
    data[1] = (uint8_t)(temp >> 8);
    data[2] = (uint8_t)temp;
    AD9959_WriteData(ACR_ADD, 3, data);
}

/**
 * @brief   写 CPOW0 通道相位转换字
 * @param   Phase: 相位值, 范围 0 ~ 16383 (对应 0° ~ 360°)
 */
void AD9959_Write_CPOW0(uint16_t Phase)
{
    uint8_t data[2];
    data[1] = (uint8_t)Phase;
    data[0] = (uint8_t)(Phase >> 8);
    AD9959_WriteData(CPOW0_ADD, 2, data);
}

/**
 * @brief   写 LSRR 线性扫描斜率寄存器
 * @param   rsrr: 上升斜率, 范围 0 ~ 255
 * @param   fsrr: 下降斜率, 范围 0 ~ 255
 */
void AD9959_Write_LSRR(uint8_t rsrr, uint8_t fsrr)
{
    uint8_t data[2];
    data[1] = rsrr;
    data[0] = fsrr;
    AD9959_WriteData(LSRR_ADD, 2, data);
}

/**
 * @brief   写 RDW 上升增量寄存器
 * @param   r_delta: 上升步进量, 0 ~ 4294967295
 */
void AD9959_Write_RDW(uint32_t r_delta)
{
    uint8_t data[4];
    data[3] = (uint8_t)r_delta;
    data[2] = (uint8_t)(r_delta >> 8);
    data[1] = (uint8_t)(r_delta >> 16);
    data[0] = (uint8_t)(r_delta >> 24);
    AD9959_WriteData(RDW_ADD, 4, data);
}

/**
 * @brief   写 FDW 下降增量寄存器
 * @param   f_delta: 下降步进量, 0 ~ 4294967295
 */
void AD9959_Write_FDW(uint32_t f_delta)
{
    uint8_t data[4];
    data[3] = (uint8_t)f_delta;
    data[2] = (uint8_t)(f_delta >> 8);
    data[1] = (uint8_t)(f_delta >> 16);
    data[0] = (uint8_t)(f_delta >> 24);
    AD9959_WriteData(FDW_ADD, 4, data);
}

/* ───────────────────────────────────────────────────────
 *  Profile 寄存器写入函数
 * ─────────────────────────────────────────────────────── */

void AD9959_Write_Profile_Fre(uint8_t profile, uint32_t data)
{
    uint8_t buf[4];
    uint32_t temp = (uint32_t)((double)data * ACC_FRE_FACTOR);
    buf[3] = (uint8_t)temp;
    buf[2] = (uint8_t)(temp >> 8);
    buf[1] = (uint8_t)(temp >> 16);
    buf[0] = (uint8_t)(temp >> 24);
    AD9959_WriteData(PROFILE_ADDR_BASE + profile, 4, buf);
}

void AD9959_Write_Profile_Ampli(uint8_t profile, uint16_t data)
{
    uint8_t buf[4] = {0x00, 0x00, 0x00, 0x00};
    buf[1] = (uint8_t)(data << 6);
    buf[0] = (uint8_t)(data >> 2);
    AD9959_WriteData(PROFILE_ADDR_BASE + profile, 4, buf);
}

void AD9959_Write_Profile_Phase(uint8_t profile, uint16_t data)
{
    uint8_t buf[4] = {0x00, 0x00, 0x00, 0x00};
    buf[1] = (uint8_t)(data << 2);
    buf[0] = (uint8_t)(data >> 6);
    AD9959_WriteData(PROFILE_ADDR_BASE + profile, 4, buf);
}

/* ───────────────────────────────────────────────────────
 *  单通道快速设置函数
 * ─────────────────────────────────────────────────────── */

void AD9959_Set_Fre(uint8_t Channel, uint32_t Freq)
{
    uint8_t ch[1] = {Channel};
    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CFTW0(Freq);
}

void AD9959_Set_Amp(uint8_t Channel, uint16_t Ampli)
{
    uint8_t ch[1] = {Channel};
    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_ACR(Ampli);
}

void AD9959_Set_Phase(uint8_t Channel, uint16_t Phase)
{
    uint8_t ch[1] = {Channel};
    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CPOW0(Phase);
}

/* ───────────────────────────────────────────────────────
 *  调制模式初始化
 * ─────────────────────────────────────────────────────── */

void AD9959_Modulation_Init(uint8_t Channel, uint8_t Modulation,
                            uint8_t Sweep_en, uint8_t Nlevel)
{
    uint8_t i;
    uint8_t ch[1] = {Channel};
    uint8_t fr1[3], fr2[2], cfr[3];

    for (i = 0; i < 3; i++)
    {
        fr1[i] = FR1_DATA[i];
        cfr[i] = CFR_DATA[i];
    }
    fr2[0] = FR2_DATA[0];
    fr2[1] = FR2_DATA[1];

    AD9959_WriteData(CSR_ADD, 1, ch);

    fr1[1] = Nlevel;
    cfr[0] = Modulation;
    cfr[1] |= Sweep_en;
    cfr[2] = 0x00;

    if (Channel != 0)
    {
        AD9959_WriteData(FR1_ADD, 3, fr1);
        AD9959_WriteData(FR2_ADD, 2, fr2);
        AD9959_WriteData(CFR_ADD, 3, cfr);
    }
}

/* ───────────────────────────────────────────────────────
 *  调制参数设置
 * ─────────────────────────────────────────────────────── */

void AD9959_SetFSK(uint8_t Channel, uint32_t *data, uint16_t Phase)
{
    uint8_t i;
    uint8_t ch[1] = {Channel};

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CPOW0(Phase);
    AD9959_Write_CFTW0(data[0]);
    for (i = 0; i < 15; i++)
        AD9959_Write_Profile_Fre(i, data[i + 1]);
}

void AD9959_SetASK(uint8_t Channel, uint16_t *data, uint32_t fre, uint16_t Phase)
{
    uint8_t i;
    uint8_t ch[1] = {Channel};

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CFTW0(fre);
    AD9959_Write_CPOW0(Phase);
    AD9959_Write_ACR(data[0]);
    for (i = 0; i < 15; i++)
        AD9959_Write_Profile_Ampli(i, data[i + 1]);
}

void AD9959_SetPSK(uint8_t Channel, uint16_t *data, uint32_t Freq)
{
    uint8_t i;
    uint8_t ch[1] = {Channel};

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CFTW0(Freq);
    AD9959_Write_CPOW0(data[0]);
    for (i = 0; i < 15; i++)
        AD9959_Write_Profile_Phase(i, data[i + 1]);
}

/* ───────────────────────────────────────────────────────
 *  扫描模式设置
 * ─────────────────────────────────────────────────────── */

void AD9959_SetFre_Sweep(uint8_t Channel, uint32_t s_data, uint32_t e_data,
                         uint32_t r_delta, uint32_t f_delta,
                         uint8_t rsrr, uint8_t fsrr,
                         uint16_t Ampli, uint16_t Phase)
{
    uint8_t ch[1] = {Channel};
    uint32_t fer_data;

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CPOW0(Phase);
    AD9959_Write_ACR(Ampli);
    AD9959_Write_LSRR(rsrr, fsrr);

    fer_data = (uint32_t)((double)r_delta * ACC_FRE_FACTOR);
    AD9959_Write_RDW(fer_data);

    fer_data = (uint32_t)((double)f_delta * ACC_FRE_FACTOR);
    AD9959_Write_FDW(fer_data);

    AD9959_Write_CFTW0(s_data);
    AD9959_Write_Profile_Fre(0, e_data);
}

void AD9959_SetAmp_Sweep(uint8_t Channel, uint32_t s_Ampli, uint16_t e_Ampli,
                         uint32_t r_delta, uint32_t f_delta,
                         uint8_t rsrr, uint8_t fsrr,
                         uint32_t fre, uint16_t Phase)
{
    uint8_t ch[1] = {Channel};
    uint8_t acr[3] = {0x00, 0x00, 0x00};

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CFTW0(fre);
    AD9959_Write_CPOW0(Phase);
    AD9959_Write_LSRR(rsrr, fsrr);

    AD9959_Write_RDW(r_delta << 22);
    AD9959_Write_FDW(f_delta << 22);

    acr[1] = (uint8_t)(s_Ampli >> 8);
    acr[2] = (uint8_t)s_Ampli;
    AD9959_WriteData(ACR_ADD, 3, acr);

    AD9959_Write_Profile_Ampli(0, e_Ampli);
}

void AD9959_SetPhase_Sweep(uint8_t Channel, uint16_t s_data, uint16_t e_data,
                           uint16_t r_delta, uint16_t f_delta,
                           uint8_t rsrr, uint8_t fsrr,
                           uint32_t fre, uint16_t Ampli)
{
    uint8_t ch[1] = {Channel};

    AD9959_WriteData(CSR_ADD, 1, ch);
    AD9959_Write_CFTW0(fre);
    AD9959_Write_ACR(Ampli);
    AD9959_Write_LSRR(rsrr, fsrr);

    AD9959_Write_RDW((uint32_t)r_delta << 18);
    AD9959_Write_FDW((uint32_t)f_delta << 18);

    AD9959_Write_CPOW0(s_data);
    AD9959_Write_Profile_Phase(0, e_data);
}
