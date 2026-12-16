/* firebot.c - FireBot Patrol behaviour
 *
 *   STOPPED --PIN + A--> SEARCH --flame--> APPROACH --20 cm--> CONFIRM --warm--> SPRAY
 *      ^                   ^  ^                |                  |               |
 *      |                   |  +---flame lost---+                  |               |
 *      B (from any state)  +--TURN AWAY <--no warmth (a lamp)-----+               |
 *                          +--------------------flame out-------------------------+
 *                                          still burning after 30 s --> TANK EMPTY
 *
 * Nothing in here waits, so B always works. Only Drivers_Task() and
 * Oled_Task() take a few milliseconds.
 */
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "firebot.h"
#include "firebot_config.h"
#include "fb_drivers.h"
#include "fb_oled.h"

extern IWDG_HandleTypeDef hiwdg;

typedef enum {
    ST_STOPPED, ST_SEARCH, ST_APPROACH, ST_CONFIRM, ST_SPRAY, ST_TURN_AWAY, ST_TANK_EMPTY, ST_TEST
} State;

static const char *const STATE_NAME[] = {
    "STOPPED", "SEARCHING", "APPROACH", "CHECKING", "SPRAYING", "TURN AWAY", "TANK EMPTY", "TESTING"
};

static State    s_state;
static uint32_t s_now;             /* HAL tick at the start of this loop    */
static uint32_t s_since;           /* when the current state began          */
static uint32_t s_flame_ok;        /* last time the flame was visible       */
static uint32_t s_turn_ms;         /* last time the robot was turning       */

static uint16_t s_flame[3];        /* strengths: left, centre, right        */
static uint16_t s_flame_max;
static int16_t  s_dist;
static int16_t  s_temp, s_hum;
static uint8_t  s_climate_ok;
static int16_t  s_temp_base;       /* air temperature without a fire        */
static uint8_t  s_have_base;

static char     s_pin[sizeof(FB_PIN_CODE)];
static uint8_t  s_pin_len;
static uint8_t  s_show_raw;
static const char *s_msg = "";
static uint32_t s_msg_ms;

static int16_t  s_angle;           /* servo sweep */
static int8_t   s_sweep_dir;
static uint32_t s_sweep_ms;
static uint8_t  s_test_step;

static uint8_t passed(uint32_t since, uint32_t ms) { return (s_now - since) >= ms; }

static void message(const char *m)
{
    s_msg    = m;
    s_msg_ms = s_now;
}

/* Every state change goes through here. All outputs return to a safe setting
   first, so the pump or motors can never be left on by accident. */
static void enter(State next)
{
    Motors_Set(0, 0);
    Servo_Set(90);
    Pump_Set(next == ST_SPRAY);
    /* alarm: from the moment the fire is confirmed until it is out */
    Buzzer_Set(next == ST_SPRAY || next == ST_TANK_EMPTY);

    s_state     = next;
    s_since     = s_now;
    s_flame_ok  = s_now;
    s_turn_ms   = s_now;
    s_angle     = 90;
    s_sweep_dir = 1;
    s_sweep_ms  = s_now;
    s_test_step = 0;
}

/* ================================ Inputs ================================ */

static void read_sensors(void)
{
    Flame_Read(s_flame);
    s_flame_max = s_flame[FLAME_C];
    if (s_flame[FLAME_L] > s_flame_max) s_flame_max = s_flame[FLAME_L];
    if (s_flame[FLAME_R] > s_flame_max) s_flame_max = s_flame[FLAME_R];

    s_dist       = Distance_Cm();
    s_climate_ok = Climate_Get(&s_temp, &s_hum);

    /* Baseline = first reading after start, and it may only go down, so heat
       from a fire never becomes the new normal. */
    if (s_climate_ok && (!s_have_base || s_temp < s_temp_base)) {
        s_temp_base = s_temp;
        s_have_base = 1;
    }
}

static void clear_pin(void)
{
    memset(s_pin, 0, sizeof s_pin);
    s_pin_len = 0;
}

static uint8_t pin_ok(void)
{
    uint8_t ok = (strcmp(s_pin, FB_PIN_CODE) == 0);
    clear_pin();
    if (!ok) message("WRONG PIN");
    return ok;
}

static void handle_key(char k)
{
    if (k == 'B') {                      /* stop: no PIN needed, works in any state */
        clear_pin();
        enter(ST_STOPPED);
        return;
    }
    if (s_state != ST_STOPPED) return;

    if (k >= '0' && k <= '9') {
        if (s_pin_len < sizeof(FB_PIN_CODE) - 1) s_pin[s_pin_len++] = k;
        else { clear_pin(); message("PIN TOO LONG"); }
    } else if (k == '*') {
        clear_pin();
    } else if (k == 'C') {
        s_show_raw = !s_show_raw;
    } else if (k == 'A') {
        if (pin_ok()) {
            s_show_raw  = 0;
            s_have_base = 0;             /* measure the room again */
            enter(ST_SEARCH);
        }
    } else if (k == 'D') {
        if (pin_ok()) enter(ST_TEST);
    }
}

/* ================================ States ================================ */

static void do_search(void)
{
    if (s_flame_max >= FB_FLAME_SEEN) enter(ST_APPROACH);
    else Motors_Set(FB_SPEED_SEARCH, -FB_SPEED_SEARCH);      /* spin right */
}

static void do_approach(void)
{
    uint16_t l = s_flame[FLAME_L], c = s_flame[FLAME_C], r = s_flame[FLAME_R];

    if (s_flame_max >= FB_FLAME_GONE) s_flame_ok = s_now;
    if (passed(s_flame_ok, FB_FLAME_LOST_MS)) { enter(ST_SEARCH); return; }

    if ((l > c + FB_FLAME_MARGIN && l >= r) || l > r + FB_FLAME_ALIGN) {
        Motors_Set(-FB_SPEED_TURN, FB_SPEED_TURN);
        s_turn_ms = s_now;
    } else if (r > c + FB_FLAME_MARGIN || r > l + FB_FLAME_ALIGN) {
        Motors_Set(FB_SPEED_TURN, -FB_SPEED_TURN);
        s_turn_ms = s_now;
    } else if (!passed(s_turn_ms, FB_LOOK_MS)) {
        Motors_Set(0, 0);                       /* wait for a fresh distance */
    } else if (s_dist == FB_DIST_ERROR) {
        Motors_Set(0, 0);                                    /* never drive blind */
        message("CHECK HC-SR04");
    } else if (s_dist <= FB_STOP_CM || c >= FB_FLAME_CLOSE) {
        enter(ST_CONFIRM);
    } else {
        /* Centre is strongest: drive, and curve until left and right read the
           same. Without this the robot passes beside the flame, outside the
           narrow beam of the HC-SR04. */
        int16_t steer = (int16_t)(((int32_t)r - (int32_t)l) / FB_STEER_DIV);
        if (steer >  FB_SPEED_DRIVE) steer =  FB_SPEED_DRIVE;
        if (steer < -FB_SPEED_DRIVE) steer = -FB_SPEED_DRIVE;
        Motors_Set((int16_t)(FB_SPEED_DRIVE + steer), (int16_t)(FB_SPEED_DRIVE - steer));
    }
}

static uint8_t is_hot(void)
{
    if (!FB_REQUIRE_HEAT || !s_climate_ok) return 1;  /* no DHT11: trust the flame sensors */
    return s_temp >= FB_HEAT_ABS_C || s_temp >= s_temp_base + FB_HEAT_RISE_C;
}

static void do_confirm(void)
{
    if (s_flame_max >= FB_FLAME_GONE) s_flame_ok = s_now;

    if (passed(s_flame_ok, FB_FLAME_LOST_MS))                     enter(ST_SEARCH);
    else if (passed(s_since, FB_CONFIRM_MIN_MS) && is_hot())      enter(ST_SPRAY);
    else if (passed(s_since, FB_CONFIRM_MS)) {
        enter(ST_TURN_AWAY);
        message("NOT A FIRE (LAMP?)");
    }
}

static void do_spray(void)
{
    if (passed(s_sweep_ms, FB_SWEEP_STEP_MS)) {
        s_sweep_ms = s_now;
        s_angle = (int16_t)(s_angle + s_sweep_dir);
        if (s_angle >= FB_SWEEP_MAX_DEG) s_sweep_dir = -1;
        if (s_angle <= FB_SWEEP_MIN_DEG) s_sweep_dir = 1;
        Servo_Set((uint8_t)s_angle);
    }

    if (s_flame[FLAME_C] >= FB_FLAME_GONE) s_flame_ok = s_now;

    if (passed(s_flame_ok, FB_FIRE_OUT_MS)) {
        enter(ST_SEARCH);
        message("FIRE OUT");
    } else if (passed(s_since, FB_SPRAY_MAX_MS)) {
        enter(ST_TANK_EMPTY);                 /* alarm stays on; refill, then press B */
    }
}

/* PIN + D: runs each output on its own to check the wiring. */
static void do_test(void)
{
    static const struct { const char *name; int16_t left, right; uint8_t servo, buzzer, pump; uint16_t ms; } T[] = {
        { "LEFT WHEELS FWD",  FB_SPEED_DRIVE, 0,  90, 0, 0, 1000 },
        { "RIGHT WHEELS FWD", 0, FB_SPEED_DRIVE,  90, 0, 0, 1000 },
        { "SERVO LEFT/RIGHT", 0, 0, FB_SWEEP_MIN_DEG, 0, 0,  700 },
        { "SERVO LEFT/RIGHT", 0, 0, FB_SWEEP_MAX_DEG, 0, 0,  700 },
        { "BUZZER",           0, 0,               90, 1, 0,  500 },
        { "PUMP",             0, 0,               90, 0, 1, 1000 }
    };

    if (s_test_step > 0) {
        if (!passed(s_since, T[s_test_step - 1].ms)) return;
        if (s_test_step == sizeof T / sizeof T[0]) {
            enter(ST_STOPPED);
            message("TEST DONE");
            return;
        }
    }
    Motors_Set(T[s_test_step].left, T[s_test_step].right);
    Servo_Set(T[s_test_step].servo);
    Buzzer_Set(T[s_test_step].buzzer);
    Pump_Set(T[s_test_step].pump);
    message(T[s_test_step].name);
    s_since = s_now;
    s_test_step++;
}

/* ================================ Display =============================== */

static void draw(void)
{
    char t[48];
    char d[12];
    uint8_t i;
    static const char side[3] = { 'L', 'C', 'R' };

    Oled_Clear();
    Oled_Text(0, 0, "   FIREBOT PATROL    ", 1);

    if (s_dist == FB_DIST_ERROR)    strcpy(d, "ERR");
    else if (s_dist >= FB_DIST_FAR) strcpy(d, "FAR");
    else                            snprintf(d, sizeof d, "%dcm", (int)s_dist);

    if (s_climate_ok) snprintf(t, sizeof t, "T:%dC H:%d%% D:%s", (int)s_temp, (int)s_hum, d);
    else              snprintf(t, sizeof t, "T:-- H:-- D:%s", d);
    Oled_Text(0, 2, t, 0);

    if (s_show_raw) {
        Oled_Text(0, 4, "FLAME LEFT  MID RIGHT", 0);
        snprintf(t, sizeof t, "NOW   %4u %4u  %4u", s_flame[0], s_flame[1], s_flame[2]);
        Oled_Text(0, 5, t, 0);
        snprintf(t, sizeof t, "SEEN>%d GONE<%d", FB_FLAME_SEEN, FB_FLAME_GONE);
        Oled_Text(0, 7, t, 0);
        return;
    }

    for (i = 0; i < 3; i++) {
        t[0] = side[i];
        t[1] = 0;
        Oled_Text((uint8_t)(i * 3), 4, t, 0);
        Oled_Bar((uint8_t)(i * 3 + 1), 4, (uint8_t)((s_flame[i] + 256u) / 512u));
    }
    Oled_Text(10, 4, STATE_NAME[s_state], 0);

    if (s_msg[0] && !passed(s_msg_ms, 2000)) {
        Oled_Text(0, 6, s_msg, 0);
    } else if (s_state == ST_STOPPED) {
        strcpy(t, "PIN: ");
        for (i = 0; i < s_pin_len; i++) t[5 + i] = '*';
        t[5 + s_pin_len] = 0;
        Oled_Text(0, 6, t, 0);
    } else if (s_state == ST_CONFIRM && s_climate_ok) {
        snprintf(t, sizeof t, "ROOM:%dC NOW:%dC", (int)s_temp_base, (int)s_temp);
        Oled_Text(0, 6, t, 0);
    }
    Oled_Text(0, 7, (s_state == ST_STOPPED) ? "A=START C=SENS D=TEST" : "B=STOP", 0);
}

/* ============================ Called by main.c ========================== */

void FB_Init(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();       /* no watchdog resets while paused in the Keil debugger */
    s_now = HAL_GetTick();
    Drivers_Init();
    clear_pin();
    enter(ST_STOPPED);
}

void FB_Loop(void)
{
    static uint32_t draw_ms, led_ms;
    char k;

    /* If the program ever hangs, the watchdog restarts the chip in about 3 s,
       which turns the pump and motors off. */
    HAL_IWDG_Refresh(&hiwdg);

    Drivers_Task();
    s_now = HAL_GetTick();
    read_sensors();

    k = Keypad_Get();
    if (k) handle_key(k);

    switch (s_state) {
        case ST_SEARCH:    do_search();   break;
        case ST_APPROACH:  do_approach(); break;
        case ST_CONFIRM:   do_confirm();  break;
        case ST_SPRAY:     do_spray();    break;
        case ST_TURN_AWAY:
            if (passed(s_since, FB_TURN_AWAY_MS)) enter(ST_SEARCH);
            else Motors_Set(FB_SPEED_TURN, -FB_SPEED_TURN);
            break;
        case ST_TEST:      do_test();     break;
        case ST_STOPPED:
        case ST_TANK_EMPTY:
        default:                          break;
    }

    if (passed(draw_ms, 150) && Oled_Ready()) {
        draw_ms = s_now;
        draw();
        Oled_Show();
    }
    Oled_Task();

    /* LED: slow blink = stopped, fast blink = active */
    if (passed(led_ms, (s_state == ST_STOPPED) ? 500 : 125)) {
        led_ms = s_now;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}
