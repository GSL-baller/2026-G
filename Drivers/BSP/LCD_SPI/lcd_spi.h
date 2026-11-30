#ifndef __LCD_SPI_H
#define __LCD_SPI_H

#include "./SYSTEM/sys/sys.h"

/* QDtech SPI TFT LCD: PB3=SCK, PB5=MOSI, PB12=RST, PB14=RS, PB15=CS, PB13=BLK */

#define LCD_W  320
#define LCD_H  480

#define WHITE  0xFFFF
#define BLACK  0x0000
#define RED    0xF800
#define GREEN  0x07E0
#define BLUE   0x001F
#define YELLOW 0xFFE0

void LCD_SPI_Init(void);
void LCD_SPI_Clear(uint16_t color);
void LCD_SPI_ShowString(uint16_t x, uint16_t y, const char *p);
void LCD_SPI_ShowNum(uint16_t x, uint16_t y, uint32_t num, uint8_t len);
uint8_t  LCD_SPI_RD_DATA(void);
uint8_t  LCD_SPI_ReadReg(uint8_t reg);
void     LCD_SPI_ReadRAM_Prepare(void);
uint16_t LCD_SPI_ReadData16(void);
uint16_t LCD_SPI_ReadPoint(uint16_t x, uint16_t y);
uint16_t LCD_SPI_ReadID(void);

#endif
