/* ssd1306.h - 128x64 OLED on I2C1. Shortened from the stm32-ssd1306 library:
 * https://github.com/afiskon/stm32-ssd1306 (MIT License, full text in ssd1306.c)
 */
#ifndef __SSD1306_H__
#define __SSD1306_H__

#include "stm32f1xx_hal.h"

#define SSD1306_I2C_PORT   hi2c1
#define SSD1306_I2C_ADDR   (0x3C << 1)     /* some screens use 0x3D */
#define SSD1306_WIDTH      128
#define SSD1306_HEIGHT     64

typedef enum { Black = 0x00, White = 0x01 } SSD1306_COLOR;

typedef struct {
    uint16_t CurrentX;
    uint16_t CurrentY;
} SSD1306_t;

typedef struct {
    uint8_t width;
    uint8_t height;
    const uint16_t *data;
} SSD1306_Font_t;

extern const SSD1306_Font_t Font_6x8;      /* 21 characters x 8 lines */

void    ssd1306_Init(void);
void    ssd1306_Fill(SSD1306_COLOR color);
void    ssd1306_UpdateScreen(void);
void    ssd1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR color);
char    ssd1306_WriteChar(char ch, SSD1306_Font_t Font, SSD1306_COLOR color);
char    ssd1306_WriteString(const char* str, SSD1306_Font_t Font, SSD1306_COLOR color);
void    ssd1306_SetCursor(uint8_t x, uint8_t y);
uint8_t ssd1306_Failed(void);              /* 1 = the screen did not answer */

#endif
