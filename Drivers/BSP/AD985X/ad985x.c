#include "AD985x.h"

uint8_t AD985x_FD;      // 倍频标志
uint8_t AD985x;         // 当前芯片型号
uint8_t LOAD_MODE;      // 加载模式: PARALLEL / SERIAL

/***************************************************************************
** 函数名称 ：void AD985x_Init(uint8_t cm ,uint8_t sp)
** 函数功能 ：初始化控制AD985x需要用到的IO口及模式串并行加载模式
** 入口参数 ：cm：要驱动的型号，AD9850;AD9851
**						sp：驱动方式，PARALLEL并行驱动；SERIAL串行驱动
** 出口参数 ：无
** 函数说明 ：无
*****************************************************************************/
void AD985x_Init(uint8_t cm, uint8_t sp)
{
    AD985x = cm;
    LOAD_MODE = sp;

    AD985x_IO_Init();

    if(AD985x == AD9850)
        AD985x_FD = AD985x_FD_0;    // AD9850 不倍频
    else if(AD985x == AD9851)
        AD985x_FD = AD985x_FD_6;    // AD9851 使能6倍频

    if(LOAD_MODE == PARALLEL)
    {
        AD985x_reset_parallel();    // 复位为并口模式
    }
    else if(LOAD_MODE == SERIAL)
    {
        // 串行模式需将 D0,D1,D2 固定为 1,1,0
        D0_H();
        D1_H();
        D2_L();
        AD985x_reset_serial();      // 复位为串口模式
    }
}

/***************************************************************************
** 函数名称 ：void AD985x_IO_Init(void)
** 函数功能 ：初始化控制AD985x需要用到的IO口
** 入口参数 ：无
** 出口参数 ：无
** 函数说明 ：无
*****************************************************************************/
void AD985x_IO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 使能 GPIOA, GPIOB 时钟
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // 1. 初始化 PA0~PA7 为推挽输出（并行数据总线）
    GPIO_InitStruct.Pin = AD985x_DATA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(AD985x_DATA_PORT, &GPIO_InitStruct);

    // 2. 初始化控制引脚 PB12,PB13,PB14 推挽输出
    GPIO_InitStruct.Pin = AD985x_RST_PIN | AD985x_CLK_PIN | AD985x_FQ_PIN;
    HAL_GPIO_Init(AD985x_RST_PORT, &GPIO_InitStruct);

    // 3. 串行数据位引脚 PA7（如果只用并行模式，此引脚也可工作，无影响）
    GPIO_InitStruct.Pin = AD985x_DATA_BIT_PIN;
    HAL_GPIO_Init(AD985x_DATA_BIT_PORT, &GPIO_InitStruct);

    // 4. 固定电平引脚 PA0,PA1,PA2（串行模式用）
    GPIO_InitStruct.Pin = D0_PIN | D1_PIN | D2_PIN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // 所有引脚初始为低电平
    HAL_GPIO_WritePin(AD985x_DATA_PORT, AD985x_DATA_PIN, GPIO_PIN_RESET);
    AD985x_rst_L();
    AD985x_clk_L();
    AD985x_fq_L();
    AD985x_bit_data_L();
    D0_L();
    D1_L();
    D2_L();
}

/***************************************************************************
** 函数名称 ：void AD985x_reset_parallel()
** 函数功能 ：AD985x复位(并口模式)
** 入口参数 ：无
** 出口参数 ：无
** 函数说明 ：无
*****************************************************************************/
void AD985x_reset_parallel(void)
{
    AD985x_clk_L();
    AD985x_fq_L();
    AD985x_rst_L();
    AD985x_rst_H();
    AD985x_rst_L();
}

/***************************************************************************
** 函数名称 ：void AD985x_reset_serial()
** 函数功能 ：AD985x复位(串口模式)
** 入口参数 ：无
** 出口参数 ：无
** 函数说明 ：无
*****************************************************************************/
void AD985x_reset_serial(void)
{
    AD985x_clk_L();
    AD985x_fq_L();
    AD985x_rst_L();
    AD985x_rst_H();
    AD985x_rst_L();

    AD985x_clk_L();
    AD985x_clk_H();
    AD985x_clk_L();

    AD985x_fq_L();
    AD985x_fq_H();
    AD985x_fq_L();
}

/***************************************************************************
** 函数名称 ：uint32_t Convert_Freq(double Real_f)
** 函数功能 ：频率数据转换
** 入口参数 ：Real_f，需要转换的频率（Hz）
** 出口参数 ：频率控制字（32位）
** 函数说明 ：
*****************************************************************************/
uint32_t Convert_Freq(double Real_f)
{
    if(AD985x == AD9850)
        return (uint32_t)(AD9850_f_Num * Real_f);
    else if(AD985x == AD9851)
        return (uint32_t)(AD9851_f_Num * Real_f);
    return 0;
}

/***************************************************************************
** 函数名称 ：void AD985x_wr_parrel(double fre, uint8_t phase, uint8_t mul)
** 函数功能 ：向AD985x中写命令与数据(并口)
** 入口参数 ：fre: 频率(Hz)
**            phase:相位 0-31，一个控制字代表11.25°
**            mul:倍频 (AD9850 此参数无效)
** 出口参数 ：无
** 函数说明 ：无
*****************************************************************************/
void AD985x_wr_parrel(double fre, uint8_t phase, uint8_t mul)
{
    uint32_t y;
    uint8_t w;

    y = Convert_Freq(fre);

    // W0: 控制字 (相位+倍频)
    w = (phase << 3) | mul;
    AD985x_DataBus(w);
    AD985x_clk_H();
    AD985x_clk_L();

    // W1: 频率字 高8位
    w = (uint8_t)(y >> 24);
    AD985x_DataBus(w);
    AD985x_clk_H();
    AD985x_clk_L();

    // W2
    w = (uint8_t)(y >> 16);
    AD985x_DataBus(w);
    AD985x_clk_H();
    AD985x_clk_L();

    // W3
    w = (uint8_t)(y >> 8);
    AD985x_DataBus(w);
    AD985x_clk_H();
    AD985x_clk_L();

    // W4
    w = (uint8_t)(y);
    AD985x_DataBus(w);
    AD985x_clk_H();
    AD985x_clk_L();

    // 更新输出
    AD985x_fq_H();
    AD985x_fq_L();
}

/***************************************************************************
** 函数名称 ：void AD985x_wr_serial(double fre, uint8_t phase, uint8_t mul)
** 函数功能 ：向AD985x中写命令与数据(串口)
** 入口参数 ：fre: 频率(Hz)
**            phase:相位 0-31
**            mul:倍频
** 出口参数 ：无
** 函数说明 ：串行模式低位在前 (LSB first)
*****************************************************************************/
void AD985x_wr_serial(double fre, uint8_t phase, uint8_t mul)
{
    uint8_t i, w;
    uint32_t y;

    y = Convert_Freq(fre);

    // 发送 W4 (LSB)
    w = (uint8_t)(y);
    for(i = 0; i < 8; i++)
    {
        if((w >> i) & 0x01)
            AD985x_bit_data_H();
        else
            AD985x_bit_data_L();
        AD985x_clk_H();
        AD985x_clk_L();
    }

    // W3
    w = (uint8_t)(y >> 8);
    for(i = 0; i < 8; i++)
    {
        if((w >> i) & 0x01)
            AD985x_bit_data_H();
        else
            AD985x_bit_data_L();
        AD985x_clk_H();
        AD985x_clk_L();
    }

    // W2
    w = (uint8_t)(y >> 16);
    for(i = 0; i < 8; i++)
    {
        if((w >> i) & 0x01)
            AD985x_bit_data_H();
        else
            AD985x_bit_data_L();
        AD985x_clk_H();
        AD985x_clk_L();
    }

    // W1
    w = (uint8_t)(y >> 24);
    for(i = 0; i < 8; i++)
    {
        if((w >> i) & 0x01)
            AD985x_bit_data_H();
        else
            AD985x_bit_data_L();
        AD985x_clk_H();
        AD985x_clk_L();
    }

    // W0 (控制字)
    w = (phase << 3) | mul;
    for(i = 0; i < 8; i++)
    {
        if((w >> i) & 0x01)
            AD985x_bit_data_H();
        else
            AD985x_bit_data_L();
        AD985x_clk_H();
        AD985x_clk_L();
    }

    // 更新输出
    AD985x_fq_H();
    AD985x_fq_L();
}

/***************************************************************************
** 函数名称 ：void AD985x_SetFre_Phase(double fre, uint8_t phase)
** 函数功能 ：设置AD985x频率及相位
** 入口参数 ：fre: 频率(Hz)
**            phase:相位 0-31
** 出口参数 ：无
** 函数说明 ：自动根据 LOAD_MODE 选择串/并行发送
*****************************************************************************/
void AD985x_SetFre_Phase(double fre, uint8_t phase)
{
    if(LOAD_MODE == PARALLEL)
        AD985x_wr_parrel(fre, phase, AD985x_FD);
    else if(LOAD_MODE == SERIAL)
        AD985x_wr_serial(fre, phase, AD985x_FD);
}
