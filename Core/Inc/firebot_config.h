/* firebot_config.h - every number you may need to tune is in this file. */
#ifndef FIREBOT_CONFIG_H
#define FIREBOT_CONFIG_H

/* ---- Keypad ---------------------------------------------------------- */
#define FB_PIN_CODE        "1234"   /* type this, then press A to start      */

/* ---- Flame sensors ---------------------------------------------------- */
/* Strength is 0..4095, bigger = stronger flame. Press C while stopped to
   see the live numbers on the OLED, then set these three from them.        */
#define FB_FLAME_ACTIVE_LOW 1       /* 1 = AO voltage drops near a flame (usual
                                       KY-026). Set 0 if the strength on the
                                       OLED goes DOWN near a flame          */
#define FB_FLAME_SEEN      1500     /* above this = a flame is there         */
#define FB_FLAME_GONE       900     /* below this = the flame is out         */
#define FB_FLAME_CLOSE     4096     /* 4096 = off. Extra stop in case the HC-SR04
                                       misses a thin candle: set it to the
                                       centre number you see at 20 cm, but only
                                       if that is clearly higher than at 40 cm */
#define FB_FLAME_MARGIN     250     /* side must beat centre by this to turn */
#define FB_FLAME_ALIGN     1200     /* left and right differ by more than this =
                                       turn on the spot before driving      */

/* ---- Driving (0..1000 = 0..100 % PWM) --------------------------------- */
#define FB_SPEED_SEARCH     600     /* turning on the spot while searching   */
#define FB_SPEED_TURN       650     /* turning toward the flame              */
#define FB_SPEED_DRIVE      600     /* driving forward                       */
#define FB_STEER_DIV          8     /* curve toward the flame while driving:
                                       smaller = sharper, bigger = gentler  */
#define FB_STOP_CM           20     /* stop this far from the flame          */

/* ---- Heat check (DHT11) ----------------------------------------------- */
#define FB_REQUIRE_HEAT       1     /* 1 = only spray if the DHT11 warms up
                                       0 = spray on the flame sensors alone */
#define FB_HEAT_RISE_C        2     /* this much warmer than at start, or    */
#define FB_HEAT_ABS_C        45     /* this hot, counts as a real fire       */
#define FB_CONFIRM_MS     15000     /* how long to wait for that warmth      */
#define FB_CONFIRM_MIN_MS  2000     /* flame must stay visible at least this */

/* ---- Spraying ---------------------------------------------------------- */
#define FB_SWEEP_MIN_DEG     45
#define FB_SWEEP_MAX_DEG    135
#define FB_SWEEP_STEP_MS     15     /* time per degree                       */
#define FB_FIRE_OUT_MS     2000     /* flame must stay gone this long        */
#define FB_SPRAY_MAX_MS   30000     /* then assume the tank is empty         */

/* ---- Other timing -------------------------------------------------------- */
#define FB_FLAME_LOST_MS   1500     /* flame missing this long = search again*/
#define FB_LOOK_MS          220     /* pause after a turn so the distance is
                                       measured in the new direction        */
#define FB_TURN_AWAY_MS    1200     /* turn away from a lamp for this long   */

/* ---- OLED ---------------------------------------------------------------- */
#define FB_OLED_ADDR       0x3C     /* some modules use 0x3D                 */

#endif
