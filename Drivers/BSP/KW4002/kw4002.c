#include "KW4002/kw4002.h"
#include "delay/delay.h"

long int ReadData;

// 原寄存器值保留不变
long int functionReg0x02R = 0x0D80C2;   // function 设置R DIVIDER OUTPUT
long int initReg0x03R   = 0x0D80C3;     // INITIALIZATION 设置R DIVIDER OUTPUT

long int functionReg0x02N = 0x0D80A2;   // function 设置N DIVIDER OUTPUT
long int initReg0x03N   = 0x0D80A3;     // INITIALIZATION 设置N DIVIDER OUTPUT

long int Reg0x02_LEDON  = 0x0D80B2;     // MUXOUT CONTROL : DVDD
long int Reg0x02_LEDOFF = 0x0D80F2;     // MUXOUT CONTROL : DGND

// 简易延时函数（保持与原逻辑一致，未使用HAL_Delay）
void Delay(unsigned int z)
{
    unsigned int i, j;
    for(i = z; i > 0; i--)
        for(j = 10; j > 0; j--);
}

void DelayMs(void)
{
    unsigned int i, j;
    for(i = 0; i < 1000; i++)
        for(j = 0; j < 1000; j++)
            Delay(1000);
}

// ADF4002 GPIO初始化（HAL库）
void InitADF4002(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 使能 GPIOC 时钟
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // 配置 PC13, PC14, PC15 为推挽输出
    GPIO_InitStruct.Pin   = PLL_SCK_PIN | PLL_SDI_PIN | PLL_SEN_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;   // 修改：HIGH -> MEDIUM
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // 初始电平：低电平
    PLL_SCK_L();
    PLL_SDI_L();
    PLL_SEN_L();

    // 原代码中的初始化操作（根据需要取消注释）
    // SendDataPll(initReg0x03R);
    // SendDataPll(functionReg0x02R);
    SendDataPll(Reg0x02_LEDOFF);   // 默认关闭LED
    // RDivideTest(1);
}

// 发送24位数据（MSB first，模拟SPI）
void SendDataPll(unsigned long int Data)
{
    unsigned char i;

    PLL_SCK_L();
    PLL_SEN_L();

    for(i = 0; i < 24; i++)
    {
        if(Data & 0x800000)
            PLL_SDI_H();
        else
            PLL_SDI_L();

        Data <<= 1;

        PLL_SCK_H();
        delay_us(1);        // 修改：Delay(100) -> delay_us(1)
        PLL_SCK_L();
        delay_us(1);        // 修改：Delay(100) -> delay_us(1)
    }

    PLL_SDI_L();

    PLL_SEN_L();
    delay_us(1);            // 修改：Delay(100) -> delay_us(1)
    PLL_SEN_H();
}

void RDivideTest(uint16_t RData)
{
    uint32_t S_R = 0;
    S_R = Pre_R + (RData << 2) + R_Address;
    SendDataPll(functionReg0x02R);
    SendDataPll(S_R);
    SendDataPll(0x000001);
}

void NDivideTest(uint16_t NData)
{
    uint32_t S_N = 0;
    S_N = Pre_N + (NData << 8) + N_Address;
    SendDataPll(functionReg0x02N);
    SendDataPll(0x000000);
    SendDataPll(S_N);
}
