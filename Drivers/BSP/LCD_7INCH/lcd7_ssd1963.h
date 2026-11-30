/**
 ****************************************************************************************************
 * @file        lcd7_ssd1963.h
 * @brief       7.0 inch 800x480 SSD1963, 16-bit FSMC driver for STM32F407ZGT6
 *
 * The driver is independent from Drivers/BSP/LCD and uses an lcd7_ prefix.
 *
 * LCD signal              STM32F407ZGT6
 * D0..D3                  PD14, PD15, PD0, PD1
 * D4..D12                 PE7..PE15
 * D13..D15                PD8..PD10
 * WR                      PD5  (FSMC_NWE)
 * RD                      PD4  (FSMC_NOE)
 * RS/DC                   PD11 (FSMC_A16)
 * CS                      PD7  (FSMC_NE1)
 * RESET                   board NRST
 * LED_A                   PB15
 ****************************************************************************************************
 */

#ifndef __LCD7_SSD1963_H
#define __LCD7_SSD1963_H

#include "./SYSTEM/sys/sys.h"

#define LCD7_WIDTH             800U
#define LCD7_HEIGHT            480U

#define LCD7_WHITE             0xFFFFU
#define LCD7_BLACK             0x0000U
#define LCD7_RED               0xF800U
#define LCD7_GREEN             0x07E0U
#define LCD7_BLUE              0x001FU
#define LCD7_YELLOW            0xFFE0U
#define LCD7_CYAN              0x07FFU
#define LCD7_MAGENTA           0xF81FU

extern uint16_t g_lcd7_width;
extern uint16_t g_lcd7_height;
extern uint16_t g_lcd7_back_color;

HAL_StatusTypeDef lcd7_init(void);
void lcd7_backlight_set(uint8_t percent);
void lcd7_display_on(void);
void lcd7_display_off(void);
uint8_t lcd7_recover_if_needed(void);

void lcd7_clear(uint16_t color);
void lcd7_set_window(uint16_t x_start, uint16_t y_start,
                     uint16_t x_end, uint16_t y_end);
void lcd7_draw_point(uint16_t x, uint16_t y, uint16_t color);
void lcd7_fill(uint16_t x_start, uint16_t y_start,
               uint16_t x_end, uint16_t y_end, uint16_t color);
void lcd7_draw_line(uint16_t x1, uint16_t y1,
                    uint16_t x2, uint16_t y2, uint16_t color);
void lcd7_draw_rectangle(uint16_t x1, uint16_t y1,
                         uint16_t x2, uint16_t y2, uint16_t color);

void lcd7_show_char(uint16_t x, uint16_t y, char chr,
                    uint8_t size, uint8_t transparent, uint16_t color);
void lcd7_show_string(uint16_t x, uint16_t y,
                      uint16_t width, uint16_t height,
                      uint8_t size, const char *text, uint16_t color);
void lcd7_show_num(uint16_t x, uint16_t y, uint32_t number,
                   uint8_t length, uint8_t size, uint16_t color);

#endif
