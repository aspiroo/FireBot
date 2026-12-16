/* fb_drivers.h - motors, servo, pump, buzzer, flame sensors, HC-SR04, DHT11, keypad */
#ifndef FB_DRIVERS_H
#define FB_DRIVERS_H

#include <stdint.h>

#define FB_DIST_FAR    999   /* nothing in range                          */
#define FB_DIST_ERROR  (-1)  /* HC-SR04 not answering: check the wiring   */

enum { FLAME_L = 0, FLAME_C = 1, FLAME_R = 2 };

void Drivers_Init(void);
void Drivers_Task(void);                         /* call on every loop    */

void Motors_Set(int16_t left, int16_t right);    /* -1000..1000, 0 = stop */
void Servo_Set(uint8_t degrees);                 /* 0..180                */
void Pump_Set(uint8_t on);
void Buzzer_Set(uint8_t on);

void    Flame_Read(uint16_t strength[3]);        /* 0..4095, bigger = stronger */
int16_t Distance_Cm(void);                       /* cm, FB_DIST_FAR or FB_DIST_ERROR */
uint8_t Climate_Get(int16_t *temp_c, int16_t *humidity); /* 1 = valid     */
char    Keypad_Get(void);                        /* new key press, or 0   */

#endif
