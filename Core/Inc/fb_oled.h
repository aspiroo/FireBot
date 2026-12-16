/* fb_oled.h - small SSD1306 128x64 text driver: 21 characters x 8 lines */
#ifndef FB_OLED_H
#define FB_OLED_H

#include <stdint.h>

void    Oled_Task(void);                 /* call on every loop; sends 1 line per call  */
uint8_t Oled_Ready(void);                /* 1 = last frame fully sent, OK to redraw    */
void    Oled_Clear(void);
void    Oled_Text(uint8_t col, uint8_t line, const char *text, uint8_t inverted);
void    Oled_Bar(uint8_t col, uint8_t line, uint8_t height);  /* height 0..8 pixels    */
void    Oled_Show(void);                 /* start sending the new frame                */

#endif
