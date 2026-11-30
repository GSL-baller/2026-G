/**
 ****************************************************************************************************
 * @file        oled.h
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2021-10-15
 * @brief       OLED 驱动代码
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 探索者 F407开发板
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 * 修改说明
 * V1.0 20211015
 * 第一次发布
 *
 ****************************************************************************************************
 */

#ifndef __OLED_H
#define __OLED_H

#include "stdlib.h"
#include "./SYSTEM/sys/sys.h"


/* 四针 SSD1306 I2C OLED：PB8=SCL，PB9=SDA，默认 7 位地址 0x3C。 */
#define OLED_I2C_GPIO_PORT              GPIOB
#define OLED_I2C_SCL_PIN                GPIO_PIN_8
#define OLED_I2C_SDA_PIN                GPIO_PIN_9
#define OLED_I2C_ADDRESS                0x3CU
#define OLED_I2C_GPIO_CLK_ENABLE()      do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

#define OLED_SCL(x)     HAL_GPIO_WritePin(OLED_I2C_GPIO_PORT, OLED_I2C_SCL_PIN, \
                                          (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define OLED_SDA(x)     HAL_GPIO_WritePin(OLED_I2C_GPIO_PORT, OLED_I2C_SDA_PIN, \
                                          (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

/* 命令/数据 定义 */
#define OLED_CMD        0       /* 写命令 */
#define OLED_DATA       1       /* 写数据 */

/******************************************************************************************/

void oled_init(void);           /* OLED初始化 */
void oled_clear(void);          /* OLED清屏 */
void oled_display_on(void);     /* 开启OLED显示 */
void oled_display_off(void);    /* 关闭OLED显示 */
void oled_refresh_gram(void);   /* 更新显存到OLED */
void oled_draw_point(uint8_t x, uint8_t y, uint8_t dot);    /* OLED画点 */
void oled_fill(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t dot);        /* OLED区域填充 */
void oled_show_char(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode); /* OLED显示字符 */
void oled_show_num(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);  /* OLED显示数字 */
void oled_show_string(uint8_t x, uint8_t y, const char *p, uint8_t size);           /* OLED显示字符串 */
#endif
