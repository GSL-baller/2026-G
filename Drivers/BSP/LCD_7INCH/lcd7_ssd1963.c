/**
 ****************************************************************************************************
 * @file        lcd7_ssd1963.c
 * @brief       STM32F407ZGT6 的 SSD1963 800×480、16 位 FSMC 七寸屏驱动
 ****************************************************************************************************
 */

#include "./BSP/LCD_7INCH/lcd7_ssd1963.h"
#include "./SYSTEM/delay/delay.h"

/*
 * Reuse the project's ASCII bitmap data with private symbol names. The original
 * LCD driver keeps its own asc2_* symbols, so both drivers remain independent.
 */
#define asc2_1206 lcd7_asc2_1206
#define asc2_1608 lcd7_asc2_1608
#define asc2_2412 lcd7_asc2_2412
#define asc2_3216 lcd7_asc2_3216
#include "./BSP/LCD/lcdfont.h"
#undef asc2_1206
#undef asc2_1608
#undef asc2_2412
#undef asc2_3216

#define LCD7_BL_PORT           GPIOB
#define LCD7_BL_PIN            GPIO_PIN_15

#define LCD7_POWER_SETTLE_MS       800U
#define LCD7_INIT_MAX_ATTEMPTS       5U
#define LCD7_INIT_VERIFY_DELAY_MS    20U
#define LCD7_INIT_RETRY_DELAY_MS     40U
#define LCD7_BACKLIGHT_START_PERCENT 20U
#define LCD7_BACKLIGHT_SETTLE_MS    120U
#define LCD7_FULL_LIGHT_SETTLE_MS    80U

/*
 * Explorer F407 wiring:
 *   CS -> PD7  (FSMC_NE1, taken from the OLED/CAMERA SDA pin)
 *   RS -> PF12 (FSMC_A6, taken from pin 21 of the onboard TFT-LCD connector)
 *
 * Bank1 NE1 base is 0x60000000. In 16-bit mode A6 appears at
 * CPU address bit 7, so the command/data structure starts at base + 0x7E.
 */
#define LCD7_BASE              ((uint32_t)(0x60000000U | 0x0000007EU))

typedef struct
{
    volatile uint16_t reg;
    volatile uint16_t ram;
} lcd7_bus_t;

#define LCD7_BUS               ((lcd7_bus_t *)LCD7_BASE)

#define SSD7_HOR_RESOLUTION    800U
#define SSD7_VER_RESOLUTION    480U
#define SSD7_HOR_PULSE_WIDTH   1U
#define SSD7_HOR_BACK_PORCH    46U
#define SSD7_HOR_FRONT_PORCH   210U
#define SSD7_VER_PULSE_WIDTH   1U
#define SSD7_VER_BACK_PORCH    23U
#define SSD7_VER_FRONT_PORCH   22U
#define SSD7_HT                (SSD7_HOR_RESOLUTION + SSD7_HOR_BACK_PORCH + SSD7_HOR_FRONT_PORCH)
#define SSD7_HPS               SSD7_HOR_BACK_PORCH
#define SSD7_VT                (SSD7_VER_RESOLUTION + SSD7_VER_BACK_PORCH + SSD7_VER_FRONT_PORCH)
#define SSD7_VPS               SSD7_VER_BACK_PORCH

static SRAM_HandleTypeDef g_lcd7_sram;
static FSMC_NORSRAM_TimingTypeDef g_lcd7_write_timing;
static uint8_t g_lcd7_readback_verified = 0U;

uint16_t g_lcd7_width = LCD7_WIDTH;
uint16_t g_lcd7_height = LCD7_HEIGHT;
uint16_t g_lcd7_back_color = LCD7_WHITE;

static void lcd7_write_reg(uint16_t command)
{
    LCD7_BUS->reg = command;
}

static void lcd7_write_data(uint16_t data)
{
    LCD7_BUS->ram = data;
}

static uint16_t lcd7_read_data(void)
{
    return LCD7_BUS->ram;
}

/* SSD1963 的 0xA1 命令返回 0x5761；本工程通过 PD4/RD 校验控制器状态。 */
static uint8_t lcd7_controller_id_ok(void)
{
    uint16_t id;

    lcd7_write_reg(0xA1U);
    (void)lcd7_read_data();
    id = (uint16_t)((lcd7_read_data() & 0x00FFU) << 8);
    id |= (uint16_t)(lcd7_read_data() & 0x00FFU);

    return (id == 0x5761U) ? 1U : 0U;
}

static void lcd7_write_command_data(uint16_t command, uint16_t data)
{
    lcd7_write_reg(command);
    lcd7_write_data(data);
}

static void lcd7_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_FSMC_CLK_ENABLE();

    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF12_FSMC;

    /* D2,D3,RD,WR,CS,D13,D14,D15,D0,D1 */
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 |
               GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
               GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* D4..D12 */
    gpio.Pin = GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
               GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 |
               GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* RS: FSMC_A6, available on pin 21 of the Explorer TFT-LCD connector. */
    gpio.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOF, &gpio);

    gpio.Pin = LCD7_BL_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LCD7_BL_PORT, &gpio);
    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
}

static HAL_StatusTypeDef lcd7_fsmc_init(void)
{
    FSMC_NORSRAM_TimingTypeDef read_timing;

    lcd7_gpio_init();

    g_lcd7_sram.Instance = FSMC_NORSRAM_DEVICE;
    g_lcd7_sram.Extended = FSMC_NORSRAM_EXTENDED_DEVICE;
    g_lcd7_sram.Init.NSBank = FSMC_NORSRAM_BANK1;
    g_lcd7_sram.Init.DataAddressMux = FSMC_DATA_ADDRESS_MUX_DISABLE;
    g_lcd7_sram.Init.MemoryType = FSMC_MEMORY_TYPE_SRAM;
    g_lcd7_sram.Init.MemoryDataWidth = FSMC_NORSRAM_MEM_BUS_WIDTH_16;
    g_lcd7_sram.Init.BurstAccessMode = FSMC_BURST_ACCESS_MODE_DISABLE;
    g_lcd7_sram.Init.WaitSignalPolarity = FSMC_WAIT_SIGNAL_POLARITY_LOW;
    g_lcd7_sram.Init.WrapMode = FSMC_WRAP_MODE_DISABLE;
    g_lcd7_sram.Init.WaitSignalActive = FSMC_WAIT_TIMING_BEFORE_WS;
    g_lcd7_sram.Init.WriteOperation = FSMC_WRITE_OPERATION_ENABLE;
    g_lcd7_sram.Init.WaitSignal = FSMC_WAIT_SIGNAL_DISABLE;
    g_lcd7_sram.Init.ExtendedMode = FSMC_EXTENDED_MODE_ENABLE;
    g_lcd7_sram.Init.AsynchronousWait = FSMC_ASYNCHRONOUS_WAIT_DISABLE;
    g_lcd7_sram.Init.WriteBurst = FSMC_WRITE_BURST_DISABLE;

    read_timing.AddressSetupTime = 15U;
    read_timing.AddressHoldTime = 0U;
    read_timing.DataSetupTime = 60U;
    read_timing.BusTurnAroundDuration = 0U;
    read_timing.CLKDivision = 0U;
    read_timing.DataLatency = 0U;
    read_timing.AccessMode = FSMC_ACCESS_MODE_A;

    g_lcd7_write_timing.AddressSetupTime = 9U;
    g_lcd7_write_timing.AddressHoldTime = 0U;
    g_lcd7_write_timing.DataSetupTime = 8U;
    g_lcd7_write_timing.BusTurnAroundDuration = 0U;
    g_lcd7_write_timing.CLKDivision = 0U;
    g_lcd7_write_timing.DataLatency = 0U;
    g_lcd7_write_timing.AccessMode = FSMC_ACCESS_MODE_A;

    return HAL_SRAM_Init(&g_lcd7_sram, &read_timing, &g_lcd7_write_timing);
}

static void lcd7_controller_init(void)
{
    lcd7_write_reg(0xE2U);
    lcd7_write_data(0x1DU);
    lcd7_write_data(0x02U);
    lcd7_write_data(0x04U);
    delay_us(100U);

    lcd7_write_command_data(0xE0U, 0x01U);
    delay_ms(10U);
    lcd7_write_command_data(0xE0U, 0x03U);
    delay_ms(12U);
    lcd7_write_reg(0x01U);
    delay_ms(10U);

    /* Vendor MRB7963 example pixel-clock parameters. */
    lcd7_write_reg(0xE6U);
    lcd7_write_data(0x03U);
    lcd7_write_data(0xFFU);
    lcd7_write_data(0xFFU);

    lcd7_write_reg(0xB0U);
    lcd7_write_data(0x00U);
    lcd7_write_data(0x00U);
    lcd7_write_data((SSD7_HOR_RESOLUTION - 1U) >> 8);
    lcd7_write_data((SSD7_HOR_RESOLUTION - 1U) & 0xFFU);
    lcd7_write_data((SSD7_VER_RESOLUTION - 1U) >> 8);
    lcd7_write_data((SSD7_VER_RESOLUTION - 1U) & 0xFFU);
    lcd7_write_data(0x00U);

    lcd7_write_reg(0xB4U);
    lcd7_write_data((SSD7_HT - 1U) >> 8);
    lcd7_write_data((SSD7_HT - 1U) & 0xFFU);
    lcd7_write_data(SSD7_HPS >> 8);
    lcd7_write_data(SSD7_HPS & 0xFFU);
    lcd7_write_data(SSD7_HOR_PULSE_WIDTH - 1U);
    lcd7_write_data(0x00U);
    lcd7_write_data(0x00U);
    lcd7_write_data(0x00U);

    lcd7_write_reg(0xB6U);
    lcd7_write_data((SSD7_VT - 1U) >> 8);
    lcd7_write_data((SSD7_VT - 1U) & 0xFFU);
    lcd7_write_data(SSD7_VPS >> 8);
    lcd7_write_data(SSD7_VPS & 0xFFU);
    lcd7_write_data(SSD7_VER_FRONT_PORCH - 1U);
    lcd7_write_data(0x00U);
    lcd7_write_data(0x00U);

    lcd7_write_command_data(0xF0U, 0x03U); /* 16-bit RGB565 MCU interface */
    lcd7_write_command_data(0x36U, 0x00U); /* Landscape, 800x480 */
    lcd7_write_reg(0x29U);

    lcd7_write_command_data(0xD0U, 0x00U);

    lcd7_write_reg(0xB8U);
    lcd7_write_data(0x07U);
    lcd7_write_data(0x01U);
    lcd7_write_command_data(0xBAU, 0x01U);
}

HAL_StatusTypeDef lcd7_init(void)
{
    HAL_StatusTypeDef status;
    uint8_t attempt;

    status = lcd7_fsmc_init();
    if (status != HAL_OK)
    {
        return status;
    }

    /* 显存清空前保持背光关闭，并通过延时和重试提高上电可靠性。 */
    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
    delay_ms(LCD7_POWER_SETTLE_MS);

    g_lcd7_readback_verified = 0U;
    for (attempt = 0U;
         attempt < LCD7_INIT_MAX_ATTEMPTS;
         attempt++)
    {
        lcd7_controller_init();
        delay_ms(LCD7_INIT_VERIFY_DELAY_MS);

        if (lcd7_controller_id_ok() != 0U)
        {
            /*
             * The first successful read proves that the controller is now
             * awake. Program the complete sequence once more so an early
             * command lost during a slow power ramp cannot survive.
             */
            lcd7_controller_init();
            delay_ms(LCD7_INIT_VERIFY_DELAY_MS);

            if (lcd7_controller_id_ok() != 0U)
            {
                g_lcd7_readback_verified = 1U;
                break;
            }
        }

        delay_ms(LCD7_INIT_RETRY_DELAY_MS);
    }

    /*
     * RD is connected in this project. Never report a successful start when
     * the SSD1963 did not answer; main() will wait and call lcd7_init() again.
     */
    if (g_lcd7_readback_verified == 0U)
    {
        HAL_GPIO_WritePin(LCD7_BL_PORT,
                          LCD7_BL_PIN,
                          GPIO_PIN_RESET);
        return HAL_ERROR;
    }

    g_lcd7_write_timing.AddressSetupTime = 9U;
    g_lcd7_write_timing.DataSetupTime = 8U;
    FSMC_NORSRAM_Extended_Timing_Init(g_lcd7_sram.Extended,
                                      &g_lcd7_write_timing,
                                      g_lcd7_sram.Init.NSBank,
                                      g_lcd7_sram.Init.ExtendedMode);

    g_lcd7_width = LCD7_WIDTH;
    g_lcd7_height = LCD7_HEIGHT;
    g_lcd7_back_color = LCD7_WHITE;

    /*
     * Reprogram once with the final FSMC timing, then start the backlight at
     * low duty.  This checks the controller again while the DC supply is
     * carrying the display load and avoids accepting a backlight-only start.
     */
    lcd7_controller_init();
    delay_ms(LCD7_INIT_VERIFY_DELAY_MS);
    if (lcd7_controller_id_ok() == 0U)
    {
        g_lcd7_readback_verified = 0U;
        HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
        return HAL_ERROR;
    }

    lcd7_clear(LCD7_WHITE);
    lcd7_backlight_set(LCD7_BACKLIGHT_START_PERCENT);
    lcd7_display_on();
    delay_ms(LCD7_BACKLIGHT_SETTLE_MS);

    if (lcd7_controller_id_ok() == 0U)
    {
        g_lcd7_readback_verified = 0U;
        HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
        return HAL_ERROR;
    }

    /*
     * Resend display-on after the supply has settled, clear once more, and
     * only then raise the backlight to its normal level.
     */
    lcd7_display_on();
    lcd7_clear(LCD7_WHITE);
    lcd7_backlight_set(100U);
    delay_ms(LCD7_FULL_LIGHT_SETTLE_MS);

    if (lcd7_controller_id_ok() == 0U)
    {
        g_lcd7_readback_verified = 0U;
        HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_SET);

    return HAL_OK;
}

void lcd7_backlight_set(uint8_t percent)
{
    uint16_t duty;

    if (percent > 100U)
    {
        percent = 100U;
    }

    duty = ((uint16_t)percent * 255U + 50U) / 100U;
    lcd7_write_reg(0xBEU);
    lcd7_write_data(0x05U);
    lcd7_write_data(duty);
    lcd7_write_data(0x01U);
    lcd7_write_data(0xFFU);
    lcd7_write_data(0x00U);
    lcd7_write_data(0x00U);
}

void lcd7_display_on(void)
{


    lcd7_write_command_data(0xF0U, 0x03U);
    lcd7_write_command_data(0x36U, 0x00U);
    lcd7_write_reg(0x29U);
    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_SET);
}

void lcd7_display_off(void)
{
    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
    lcd7_write_reg(0x28U);
}

uint8_t lcd7_recover_if_needed(void)
{
    uint8_t attempt;
    uint8_t recovered;

    /* 仅在启动阶段已经确认 RD 读回有效时执行在线健康检查。 */
    if (g_lcd7_readback_verified == 0U)
    {
        return 0U;
    }

    if (lcd7_controller_id_ok() != 0U)
    {
        return 0U;
    }

    HAL_GPIO_WritePin(LCD7_BL_PORT, LCD7_BL_PIN, GPIO_PIN_RESET);
    recovered = 0U;

    for (attempt = 0U; attempt < 3U; attempt++)
    {
        lcd7_controller_init();
        delay_ms(20U);

        if (lcd7_controller_id_ok() != 0U)
        {
            recovered = 1U;
            break;
        }

        delay_ms(20U);
    }

    if (recovered == 0U)
    {
        return 0U;
    }

    /* 软复位后恢复背光和显示状态，由上层重新绘制当前页面。 */
    lcd7_backlight_set(100U);
    lcd7_display_on();
    return 1U;
}

void lcd7_set_window(uint16_t x_start, uint16_t y_start,
                     uint16_t x_end, uint16_t y_end)
{
    lcd7_write_reg(0x2AU);
    lcd7_write_data(x_start >> 8);
    lcd7_write_data(x_start & 0xFFU);
    lcd7_write_data(x_end >> 8);
    lcd7_write_data(x_end & 0xFFU);

    lcd7_write_reg(0x2BU);
    lcd7_write_data(y_start >> 8);
    lcd7_write_data(y_start & 0xFFU);
    lcd7_write_data(y_end >> 8);
    lcd7_write_data(y_end & 0xFFU);
    lcd7_write_reg(0x2CU);
}

void lcd7_clear(uint16_t color)
{
    uint32_t count;

    lcd7_set_window(0U, 0U, g_lcd7_width - 1U, g_lcd7_height - 1U);
    count = (uint32_t)g_lcd7_width * (uint32_t)g_lcd7_height;
    while (count-- != 0U)
    {
        LCD7_BUS->ram = color;
    }
}

void lcd7_draw_point(uint16_t x, uint16_t y, uint16_t color)
{
    if ((x >= g_lcd7_width) || (y >= g_lcd7_height))
    {
        return;
    }

    lcd7_set_window(x, y, x, y);
    LCD7_BUS->ram = color;
}

void lcd7_fill(uint16_t x_start, uint16_t y_start,
               uint16_t x_end, uint16_t y_end, uint16_t color)
{
    uint32_t count;

    if ((x_start > x_end) || (y_start > y_end) ||
        (x_start >= g_lcd7_width) || (y_start >= g_lcd7_height))
    {
        return;
    }

    if (x_end >= g_lcd7_width)
    {
        x_end = g_lcd7_width - 1U;
    }
    if (y_end >= g_lcd7_height)
    {
        y_end = g_lcd7_height - 1U;
    }

    lcd7_set_window(x_start, y_start, x_end, y_end);
    count = (uint32_t)(x_end - x_start + 1U) *
            (uint32_t)(y_end - y_start + 1U);
    while (count-- != 0U)
    {
        LCD7_BUS->ram = color;
    }
}

void lcd7_draw_line(uint16_t x1, uint16_t y1,
                    uint16_t x2, uint16_t y2, uint16_t color)
{
    int32_t dx = (x2 >= x1) ? (int32_t)(x2 - x1) : (int32_t)(x1 - x2);
    int32_t sx = (x1 < x2) ? 1 : -1;
    int32_t dy = (y2 >= y1) ? -(int32_t)(y2 - y1) : -(int32_t)(y1 - y2);
    int32_t sy = (y1 < y2) ? 1 : -1;
    int32_t error = dx + dy;
    int32_t error2;

    while (1)
    {
        lcd7_draw_point(x1, y1, color);
        if ((x1 == x2) && (y1 == y2))
        {
            break;
        }

        error2 = error << 1;
        if (error2 >= dy)
        {
            error += dy;
            x1 = (uint16_t)((int32_t)x1 + sx);
        }
        if (error2 <= dx)
        {
            error += dx;
            y1 = (uint16_t)((int32_t)y1 + sy);
        }
    }
}

void lcd7_draw_rectangle(uint16_t x1, uint16_t y1,
                         uint16_t x2, uint16_t y2, uint16_t color)
{
    lcd7_draw_line(x1, y1, x2, y1, color);
    lcd7_draw_line(x2, y1, x2, y2, color);
    lcd7_draw_line(x2, y2, x1, y2, color);
    lcd7_draw_line(x1, y2, x1, y1, color);
}

void lcd7_show_char(uint16_t x, uint16_t y, char chr,
                    uint8_t size, uint8_t transparent, uint16_t color)
{
    uint8_t byte_value;
    uint8_t bit;
    uint16_t byte_index;
    uint16_t byte_count;
    uint16_t y_origin = y;
    const unsigned char *font;

    if ((chr < ' ') || (chr > '~'))
    {
        return;
    }

    chr = (char)(chr - ' ');
    byte_count = (uint16_t)(size / 8U + ((size % 8U) ? 1U : 0U)) *
                 (uint16_t)(size / 2U);

    switch (size)
    {
        case 12U: font = lcd7_asc2_1206[(uint8_t)chr]; break;
        case 16U: font = lcd7_asc2_1608[(uint8_t)chr]; break;
        case 24U: font = lcd7_asc2_2412[(uint8_t)chr]; break;
        case 32U: font = lcd7_asc2_3216[(uint8_t)chr]; break;
        default: return;
    }

    for (byte_index = 0U; byte_index < byte_count; byte_index++)
    {
        byte_value = font[byte_index];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((byte_value & 0x80U) != 0U)
            {
                lcd7_draw_point(x, y, color);
            }
            else if (transparent == 0U)
            {
                lcd7_draw_point(x, y, g_lcd7_back_color);
            }

            byte_value <<= 1;
            y++;
            if ((y - y_origin) == size)
            {
                y = y_origin;
                x++;
                break;
            }
        }
    }
}

void lcd7_show_string(uint16_t x, uint16_t y,
                      uint16_t width, uint16_t height,
                      uint8_t size, const char *text, uint16_t color)
{
    uint16_t x_origin = x;
    uint16_t x_limit = x + width;
    uint16_t y_limit = y + height;

    if (text == NULL)
    {
        return;
    }

    while ((*text >= ' ') && (*text <= '~'))
    {
        if ((uint16_t)(x + size / 2U) > x_limit)
        {
            x = x_origin;
            y = (uint16_t)(y + size);
        }
        if ((uint16_t)(y + size) > y_limit)
        {
            break;
        }

        lcd7_show_char(x, y, *text, size, 0U, color);
        x = (uint16_t)(x + size / 2U);
        text++;
    }
}

static uint32_t lcd7_pow10(uint8_t exponent)
{
    uint32_t result = 1U;

    while (exponent-- != 0U)
    {
        result *= 10U;
    }
    return result;
}

void lcd7_show_num(uint16_t x, uint16_t y, uint32_t number,
                   uint8_t length, uint8_t size, uint16_t color)
{
    uint8_t index;
    uint8_t digit;
    uint8_t started = 0U;

    for (index = 0U; index < length; index++)
    {
        digit = (uint8_t)((number /
                lcd7_pow10((uint8_t)(length - index - 1U))) % 10U);

        if ((started == 0U) && (index < (uint8_t)(length - 1U)) &&
            (digit == 0U))
        {
            lcd7_show_char(x, y, ' ', size, 0U, color);
        }
        else
        {
            started = 1U;
            lcd7_show_char(x, y, (char)('0' + digit), size, 0U, color);
        }
        x = (uint16_t)(x + size / 2U);
    }
}
