#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"

static I2C_HandleTypeDef hi2c2;
#define RDA5820_ADDR    0x11

void MX_I2C2_Init(void)
{
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* PB10=SCL，PB11=SDA */
    GPIO_InitStruct.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    hi2c2.Instance              = I2C2;
    hi2c2.Init.ClockSpeed       = 50000;
    hi2c2.Init.DutyCycle        = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1      = 0;
    hi2c2.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2      = 0;
    hi2c2.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;

    HAL_I2C_Init(&hi2c2);
}

// 写寄存器
void RDA5820_WriteReg(uint8_t reg, uint16_t data)
{
    uint8_t buf[3];
    buf[0] = reg;
    buf[1] = (data >> 8) & 0xFF;
    buf[2] = data & 0xFF;
    HAL_I2C_Master_Transmit(&hi2c2, RDA5820_ADDR << 1, buf, 3, 100);
}

// 读寄存器
uint16_t RDA5820_ReadReg(uint8_t reg)
{
    uint8_t buf[2] = {0xFF, 0xFF};

    if (HAL_I2C_Master_Transmit(&hi2c2, RDA5820_ADDR << 1,
                               &reg, 1, 100) != HAL_OK)
    {
        return 0xFFFF;
    }
    if (HAL_I2C_Master_Receive(&hi2c2, RDA5820_ADDR << 1,
                              buf, 2, 100) != HAL_OK)
    {
        return 0xFFFF;
    }
    return (buf[0] << 8) | buf[1];
}

// RDA5820初始化
void RDA5820_Init(void)
{
    MX_I2C2_Init();
    RDA5820_WriteReg(0x02, 0x0002);   // 软复位
    HAL_Delay(400);
    RDA5820_WriteReg(0x02, 0x0001);   // 使能时钟
    HAL_Delay(800);
    RDA5820_WriteReg(0x02, 0xD201);   // 上电 + 音频输出 + 使能
    HAL_Delay(100);                    // 等待芯片内部模拟电路稳定
}

// 获取ID
uint16_t RDA5820_GetID(void)
{
    return RDA5820_ReadReg(0x00);
}

// 设置接收模式
void Rda5820RxMode(void)
{
    uint16_t temp = RDA5820_ReadReg(0x40);
    temp &= 0xfff0;
    RDA5820_WriteReg(0x40, temp);
}

// 设置音量 0~15
void Rda5820VolSet(uint8_t vol)
{
    uint16_t temp = RDA5820_ReadReg(0x05);
    temp &= 0xFFF0;
    temp |= vol & 0x0F;
    RDA5820_WriteReg(0x05, temp);
}

// 获取信号强度
uint16_t RDA5820_GetRSS(void)
{
    uint16_t data = RDA5820_ReadReg(0x0B);
    return data >> 9;
}

// 设置工作频段
void Rda5820BandSet(uint8_t band)
{
    uint16_t temp = RDA5820_ReadReg(0x03);
    temp &= 0xFFF3;
    temp |= band << 2;
    RDA5820_WriteReg(0x03, temp);
}

// 设置步进
void Rda5820SpaceSet(uint8_t spc)
{
    uint16_t temp = RDA5820_ReadReg(0x03);
    temp &= 0xFFFC;
    temp |= spc;
    RDA5820_WriteReg(0x03, temp);
}

// 设置频率
void Rda5820FreqSet(uint16_t freq)
{
    uint16_t temp, spc = 0, band = 0, fbtm, chan;

    temp = RDA5820_ReadReg(0x03);
    temp &= 0x001F;
    band = (temp >> 2) & 0x03;
    spc = temp & 0x03;

    if (spc == 0) spc = 10;
    else if (spc == 1) spc = 20;
    else spc = 5;

    if (band == 0) fbtm = 8700;
    else if (band == 1 || band == 2) fbtm = 7600;
    else fbtm = RDA5820_ReadReg(0x53) * 10;

    chan = (freq - fbtm) / spc;
    chan &= 0x3FF;

    temp |= chan << 6;
    temp |= 1 << 4;

    RDA5820_WriteReg(0x03, temp);
    HAL_Delay(20);
    while ((RDA5820_ReadReg(0x0B) & (1 << 7)) == 0);
}

// 获取频率
uint16_t Rda5820FreqGet(void)
{
    uint16_t temp, spc = 0, band = 0, fbtm, chan;

    temp = RDA5820_ReadReg(0x03);
    chan = temp >> 6;
    band = (temp >> 2) & 0x03;
    spc = temp & 0x03;

    if (spc == 0) spc = 10;
    else if (spc == 1) spc = 20;
    else spc = 5;

    if (band == 0) fbtm = 8700;
    else if (band == 1 || band == 2) fbtm = 7600;
    else fbtm = RDA5820_ReadReg(0x53) * 10;

    return fbtm + chan * spc;
}

// 设置静音  0静音 1不静音
void Rda5820MuteSet(uint8_t mute)
{
    uint16_t temp = RDA5820_ReadReg(0x02);
    if (mute) temp |= 1 << 14;
    else temp &= ~(1 << 14);
    RDA5820_WriteReg(0x02, temp);
}

// 开启搜台
void RdaSeek(void)
{
    uint16_t temp, count = 0;
    temp = RDA5820_ReadReg(0x02);
    temp |= 0x0100;
    RDA5820_WriteReg(0x02, temp);

    do
    {
        HAL_Delay(20);
        temp = RDA5820_ReadReg(0x02);
        temp &= 0x0100;
        count++;
        if (count > 5000) return;
    } while (temp == 0x0100);
}

// 开启接收模式
void RX_Fm(void)
{
    Rda5820RxMode();
    Rda5820VolSet(1);
    Rda5820FreqSet(10430);
}
