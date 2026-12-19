/* firebot.c - what the robot does. Only 4 states:
 *
 *   STOPPED --A--> SEARCH --reading above SEEN--> GO TO FIRE --near--> SPRAY
 *      ^             ^  ^                             |                  |
 *      |             |  +--------- fire lost ---------+                  |
 *      |             +------------ reading below GONE (fire out) --------+
 *      +-- B (from any state)
 *
 * Part 1 = hardware (motors, sensors, keypad). Part 2 = behaviour and screen.
 * All numbers are in firebot.h. Pin names come from main.h (CubeMX User Labels).
 * Nothing waits longer than a moment, so B always works.
 */
#include <stdio.h>
#include "main.h"
#include "firebot.h"
#include "ssd1306.h"

/* Made by CubeMX in main.c */
extern ADC_HandleTypeDef  hadc1;
extern I2C_HandleTypeDef  hi2c1;
extern IWDG_HandleTypeDef hiwdg;
extern TIM_HandleTypeDef  htim1;   /* CH1 = ENA, left motors          */
extern TIM_HandleTypeDef  htim3;   /* CH1 = servo                     */
extern TIM_HandleTypeDef  htim4;   /* CH4 = ENB, right motors         */

#define FB_DIST_FAR    999   /* nothing in range                          */
#define FB_DIST_ERROR  (-1)  /* HC-SR04 not answering: check the wiring   */

enum { FLAME_L = 0, FLAME_C = 1, FLAME_R = 2 };

/* ######################################################################## */
/* #                          PART 1: HARDWARE                            # */
/* ######################################################################## */

/* Microsecond timing uses the cycle counter inside the CPU, so no timer has to
   be set in CubeMX for it. */
static uint32_t cycles(void)              { return DWT->CYCCNT; }
static uint32_t us_since(uint32_t t0)     { return (cycles() - t0) / (SystemCoreClock / 1000000u); }
static void     delay_us(uint32_t us)     { uint32_t t0 = cycles(); while (us_since(t0) < us) { } }

/* ===================== Motors, servo, pump, buzzer ===================== */

static int16_t clamp1000(int16_t v)
{
    if (v > 1000)  return 1000;
    if (v < -1000) return -1000;
    return v;
}

static void Motors_Set(int16_t left, int16_t right)
{
    left  = clamp1000(left);
    right = clamp1000(right);
    if (FB_LEFT_REVERSED)  left  = (int16_t)-left;
    if (FB_RIGHT_REVERSED) right = (int16_t)-right;

    HAL_GPIO_WritePin(MOT_IN1_GPIO_Port, MOT_IN1_Pin, (left  > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN2_GPIO_Port, MOT_IN2_Pin, (left  < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN3_GPIO_Port, MOT_IN3_Pin, (right > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN4_GPIO_Port, MOT_IN4_Pin, (right < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)((left  < 0) ? -left  : left));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (uint32_t)((right < 0) ? -right : right));
}

static void Servo_Set(uint8_t degrees)
{
    if (degrees > 180) degrees = 180;
    /* 0.5 ms = 0 deg, 2.5 ms = 180 deg */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 500u + ((uint32_t)degrees * 2000u) / 180u);
}

static void Pump_Set(uint8_t on)
{
    HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Buzzer_Set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ============================ Flame sensors ============================ */

#define FLAME_SAMPLES 16
/* Filled by DMA forever: PA0 PA1 PA2 PA0 PA1 PA2 ... Averaging 16 removes noise. */
static volatile uint16_t s_adc[3 * FLAME_SAMPLES];

static void Flame_Read(uint16_t strength[3])
{
    uint8_t ch, i;
    for (ch = 0; ch < 3; ch++) {
        uint32_t sum = 0;
        for (i = 0; i < FLAME_SAMPLES; i++) sum += s_adc[3 * i + ch];
        sum /= FLAME_SAMPLES;
        if (FB_FLAME_ACTIVE_LOW) sum = 4095u - sum;
        strength[FB_SWAP_IR_SIDES ? 2 - ch : ch] = (uint16_t)sum;
    }
}

/* =============================== HC-SR04 =============================== */

#define SONAR_PERIOD_MS   60
#define SONAR_MAX_MISSES  5
#define SONAR_STUCK_MS    1000

enum { ECHO_WAIT_RISE, ECHO_WAIT_FALL, ECHO_DONE };

static volatile uint8_t  s_echo_state = ECHO_DONE;
static volatile uint32_t s_echo_t0, s_echo_us;

static uint32_t s_ping_ms;
static uint32_t s_high_since;
static uint8_t  s_was_high;
static uint8_t  s_pinged;
static uint8_t  s_misses;
static uint8_t  s_echo_stuck;
static int16_t  s_hist[3] = { FB_DIST_FAR, FB_DIST_FAR, FB_DIST_FAR };
static uint8_t  s_hist_i;

/* Called by the HAL on both edges of ECHO (PA5, EXTI line 5). */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now = cycles();
    if (GPIO_Pin != US_ECHO_Pin) return;

    if (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
        if (s_echo_state == ECHO_WAIT_RISE) {
            s_echo_t0    = now;
            s_echo_state = ECHO_WAIT_FALL;
        }
    } else if (s_echo_state == ECHO_WAIT_FALL) {
        s_echo_us    = (now - s_echo_t0) / (SystemCoreClock / 1000000u);
        s_echo_state = ECHO_DONE;
    }
}

static void sonar_push(int16_t cm)
{
    s_hist[s_hist_i] = cm;
    s_hist_i = (uint8_t)((s_hist_i + 1) % 3);
}

static void sonar_task(uint32_t now)
{
    if (now - s_ping_ms < SONAR_PERIOD_MS) return;
    s_ping_ms = now;

    /* ECHO still high: some modules hold it up to 200 ms when nothing is in
       range. Forever high means a wiring fault. */
    if (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
        if (!s_was_high) { s_was_high = 1; s_high_since = now; }
        if (now - s_high_since > SONAR_STUCK_MS) { s_misses = SONAR_MAX_MISSES; s_echo_stuck = 1; }
        return;
    }
    s_was_high   = 0;
    s_echo_stuck = 0;

    /* Result of the previous ping */
    if (s_pinged) {
        if (s_echo_state == ECHO_DONE) {
            uint32_t cm = s_echo_us / 58u;
            if (cm > 400) cm = FB_DIST_FAR;
            s_misses = 0;
            sonar_push((int16_t)cm);
        } else if (s_misses < SONAR_MAX_MISSES) {
            s_misses++;                     /* no echo pulse at all */
        }
    }

    s_echo_state = ECHO_WAIT_RISE;
    s_pinged = 1;
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
    delay_us(12);
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
}

static int16_t Distance_Cm(void)
{
    int16_t a = s_hist[0], b = s_hist[1], c = s_hist[2];
    if (s_misses >= SONAR_MAX_MISSES) return FB_DIST_ERROR;
    /* median of three: one wrong reading is ignored */
    if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
    if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
    return c;
}

/* ================================ DHT11 ================================ */

#define DHT_PERIOD_MS   1500
#define DHT_START_MS    20
#define DHT_MAX_FAILS   4

static uint32_t s_dht_ms;
static uint8_t  s_dht_starting;
static uint8_t  s_dht_fails = DHT_MAX_FAILS;    /* invalid until the first good read */
static int16_t  s_temp, s_hum;
static const char *s_dht_error = "WAIT";        /* shown on the screen */

/* PB11: output 1 = pull the line low, output 0 = let go and listen (pull-up on) */
static void dht_line(uint8_t output)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin   = DHT_DATA_Pin;
    g.Mode  = output ? GPIO_MODE_OUTPUT_OD : GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    if (output) HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_RESET);
    HAL_GPIO_Init(DHT_DATA_GPIO_Port, &g);
}

/* Wait until the line reaches a level. Returns the time in us, or 0 = too long. */
static uint32_t dht_wait(GPIO_PinState level, uint32_t timeout_us)
{
    uint32_t t0 = cycles();
    while (HAL_GPIO_ReadPin(DHT_DATA_GPIO_Port, DHT_DATA_Pin) != level) {
        if (us_since(t0) > timeout_us) return 0;
    }
    return us_since(t0) + 1;
}

/* Reads the 40-bit answer, about 4 ms. Returns 1 if it is good. */
static uint8_t dht_read(void)
{
    uint8_t d[5] = { 0, 0, 0, 0, 0 };
    uint8_t i;

    dht_line(0);
    s_dht_error = "LINE LOW";                        /* wire on GND or no power */
    if (!dht_wait(GPIO_PIN_SET,   100)) return 0;
    s_dht_error = "NO ANSWER";                       /* wrong pin or no power   */
    if (!dht_wait(GPIO_PIN_RESET, 200)) return 0;    /* sensor answers: 80 us low  */
    s_dht_error = "BAD DATA";                        /* loose wire or noise     */
    if (!dht_wait(GPIO_PIN_SET,   200)) return 0;    /*                 80 us high */
    if (!dht_wait(GPIO_PIN_RESET, 200)) return 0;

    for (i = 0; i < 40; i++) {
        uint32_t low, high;
        low  = dht_wait(GPIO_PIN_SET,   200);        /* always about 50 us      */
        high = dht_wait(GPIO_PIN_RESET, 200);        /* 27 us = 0, 70 us = 1    */
        if (!low || !high) return 0;
        d[i / 8] = (uint8_t)((d[i / 8] << 1) | (high > low));
    }
    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return 0;
    if (d[0] == 0 && d[2] == 0) return 0;

    s_hum  = d[0];
    s_temp = d[2];
    return 1;
}

static void dht_task(uint32_t now)
{
    if (!s_dht_starting) {
        if (now - s_dht_ms >= DHT_PERIOD_MS) {
            dht_line(1);
            s_dht_starting = 1;
            s_dht_ms = now;
        }
    } else if (now - s_dht_ms >= DHT_START_MS) {
        s_dht_starting = 0;
        s_dht_ms = now;
        if (dht_read())                       s_dht_fails = 0;
        else if (s_dht_fails < DHT_MAX_FAILS) s_dht_fails++;
    }
}

static uint8_t Climate_Get(int16_t *temp_c, int16_t *humidity)
{
    *temp_c   = s_temp;
    *humidity = s_hum;
    return s_dht_fails < DHT_MAX_FAILS;
}

/* ============================= 4x4 keypad ============================== */

static const char KEYMAP[4][4] = {
    { '1', '2', '3', 'A' },
    { '4', '5', '6', 'B' },
    { '7', '8', '9', 'C' },
    { '*', '0', '#', 'D' }
};
static char     s_key_last, s_key_new;
static uint8_t  s_key_count;
static uint32_t s_key_ms;

static char keypad_scan(void)
{
    GPIO_TypeDef *const rp[4] = { KP_R1_GPIO_Port, KP_R2_GPIO_Port, KP_R3_GPIO_Port, KP_R4_GPIO_Port };
    const uint16_t      rn[4] = { KP_R1_Pin, KP_R2_Pin, KP_R3_Pin, KP_R4_Pin };
    GPIO_TypeDef *const cp[4] = { KP_C1_GPIO_Port, KP_C2_GPIO_Port, KP_C3_GPIO_Port, KP_C4_GPIO_Port };
    const uint16_t      cn[4] = { KP_C1_Pin, KP_C2_Pin, KP_C3_Pin, KP_C4_Pin };
    char key = 0;
    uint8_t r, c;

    for (r = 0; r < 4; r++) {
        HAL_GPIO_WritePin(rp[r], rn[r], GPIO_PIN_RESET);
        delay_us(10);
        for (c = 0; c < 4; c++) {
            if (!key && HAL_GPIO_ReadPin(cp[c], cn[c]) == GPIO_PIN_RESET) key = KEYMAP[r][c];
        }
        HAL_GPIO_WritePin(rp[r], rn[r], GPIO_PIN_SET);
        delay_us(5);
    }
    return key;
}

static void keypad_task(uint32_t now)
{
    char k;
    if (now - s_key_ms < 10) return;
    s_key_ms = now;

    k = keypad_scan();
    if (k != s_key_last) {
        s_key_last  = k;
        s_key_count = 0;
    } else if (s_key_count < 3) {
        /* same key for 30 ms = a real press; reported once */
        if (++s_key_count == 3 && k) s_key_new = k;
    }
}

static char Keypad_Get(void)
{
    char k = s_key_new;
    s_key_new = 0;
    return k;
}

/* =============================== Common ================================ */

static void Drivers_Init(void)
{
    GPIO_InitTypeDef g = { 0 };

    /* CPU cycle counter on */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* Ultrasound and DHT11 pins are set here too, so a wrong CubeMX setting
       cannot break them */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
    g.Pin   = US_TRIG_Pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(US_TRIG_GPIO_Port, &g);
    g.Pin   = US_ECHO_Pin;
    g.Mode  = GPIO_MODE_IT_RISING_FALLING;
    HAL_GPIO_Init(US_ECHO_GPIO_Port, &g);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    dht_line(0);

    Motors_Set(0, 0);
    Pump_Set(0);
    Buzzer_Set(0);
    Servo_Set(90);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc, 3 * FLAME_SAMPLES);
    /* The readings arrive by themselves; its interrupts would only disturb the DHT11 */
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
}

static void Drivers_Task(void)
{
    uint32_t now = HAL_GetTick();
    sonar_task(now);
    dht_task(now);
    keypad_task(now);
}

/* ######################################################################## */
/* #                          PART 2: BEHAVIOUR                           # */
/* ######################################################################## */

typedef enum { STOPPED, SEARCH, GO, SPRAY } State;
static const char *const STATE_NAME[] = { "STOPPED", "SEARCH", "GO TO FIRE", "SPRAY" };

typedef enum { STAY, FORWARD, BACK, LEFT, RIGHT } Move;

static State       s_state;
static uint32_t    s_now;            /* time now, in ms                        */
static uint32_t    s_since;          /* when this state (or search move) began */
static const char *s_action = "";    /* what it is doing now, for the screen   */

static uint16_t    s_fire[3];        /* readings: left, centre, right          */
static uint16_t    s_max;            /* the biggest of the three               */
static Move        s_side;           /* where the fire is: LEFT, FORWARD, RIGHT */
static uint32_t    s_low_ms;         /* last time the reading was below SEEN   */
static uint32_t    s_high_ms;        /* last time the reading was above GONE   */
static int16_t     s_dist;           /* cm, FB_DIST_FAR or FB_DIST_ERROR       */

static uint8_t     s_step;           /* which search move                      */
static int16_t     s_adjust;         /* added to all fire limits with * and #  */
static int8_t      s_test = -1;      /* which test is running, -1 = none       */
static uint8_t     s_pump;
static int16_t     s_angle = FB_NOZZLE_CENTRE;
static int16_t     s_swing;
static int8_t      s_swing_dir = 1;
static uint32_t    s_servo_ms;
static uint32_t    s_out_ms;         /* when the last fire went out            */
static uint8_t     s_fires_out;      /* how many fires were put out            */

static uint8_t above(int16_t limit) { return (int16_t)s_max >= limit + s_adjust; }
static uint8_t passed(uint32_t since, uint32_t ms) { return (s_now - since) >= ms; }

/* =============================== Outputs ================================ */

static void drive(Move m)
{
    switch (m) {
        case FORWARD: Motors_Set( FB_SPEED_DRIVE,  FB_SPEED_DRIVE); s_action = "FORWARD";    break;
        case BACK:    Motors_Set(-FB_SPEED_DRIVE, -FB_SPEED_DRIVE); s_action = "BACK";       break;
        case LEFT:    Motors_Set( FB_TURN_INNER,   FB_TURN_OUTER);  s_action = "TURN LEFT";  break;
        case RIGHT:   Motors_Set( FB_TURN_OUTER,   FB_TURN_INNER);  s_action = "TURN RIGHT"; break;
        default:      Motors_Set(0, 0);                             s_action = "LOOKING";    break;
    }
}

static void pump(uint8_t on)
{
    s_pump = on;
    Pump_Set(on);
}

static void nozzle_now(int16_t angle)
{
    s_angle = angle;
    Servo_Set((uint8_t)(FB_SERVO_FLIP ? 180 - angle : angle));
}

/* Turn the nozzle smoothly to the side with the fire. With swing = 1 it also
   swings left and right around it, so the water is spread. */
static void nozzle_follow(uint8_t swing)
{
    int16_t target = FB_NOZZLE_CENTRE;

    if (!passed(s_servo_ms, 20)) return;
    s_servo_ms = s_now;

    if (s_side == LEFT)  target = FB_NOZZLE_LEFT;
    if (s_side == RIGHT) target = FB_NOZZLE_RIGHT;
    if (swing) {
        s_swing = (int16_t)(s_swing + s_swing_dir);
        if (s_swing >=  FB_NOZZLE_SWEEP) s_swing_dir = -1;
        if (s_swing <= -FB_NOZZLE_SWEEP) s_swing_dir =  1;
        target = (int16_t)(target + s_swing);
    }
    if      (target > s_angle + 3) target = (int16_t)(s_angle + 3);
    else if (target < s_angle - 3) target = (int16_t)(s_angle - 3);
    nozzle_now(target);
}

/* Every change of state goes through here, so the wheels always stop and the
   pump and buzzer are on only in SPRAY. */
static void enter(State next)
{
    drive(STAY);
    pump(next == SPRAY);
    Buzzer_Set(next == SPRAY);
    if (next == STOPPED || next == SEARCH) nozzle_now(FB_NOZZLE_CENTRE);
    if (next == STOPPED) s_action = "READY";
    s_state = next;
    s_since = s_now;
    s_test  = -1;
}

/* ================================ Inputs ================================ */

static void read_sensors(void)
{
    uint16_t l, c, r;

    Flame_Read(s_fire);
    l = s_fire[FLAME_L];
    c = s_fire[FLAME_C];
    r = s_fire[FLAME_R];

    s_max = c;
    if (l > s_max) s_max = l;
    if (r > s_max) s_max = r;

    if      (l > c + FB_SIDE_MARGIN && l >= r) s_side = LEFT;
    else if (r > c + FB_SIDE_MARGIN)           s_side = RIGHT;
    else                                       s_side = FORWARD;

    if (!above(FB_FIRE_SEEN)) s_low_ms  = s_now;
    if (above(FB_FIRE_GONE))  s_high_ms = s_now;

    s_dist = Distance_Cm();
}

/* Number keys while STOPPED: run one output for a moment to check the wiring. */
static const struct { const char *name; Move move; int16_t angle; uint8_t buzzer, pump; uint16_t ms; } TEST[] = {
    { "TEST 1 FORWARD",    FORWARD, FB_NOZZLE_CENTRE, 0, 0, 3000 },
    { "TEST 2 BACK",       BACK,    FB_NOZZLE_CENTRE, 0, 0, 3000 },
    { "TEST 3 TURN LEFT",  LEFT,    FB_NOZZLE_CENTRE, 0, 0, 3000 },
    { "TEST 4 TURN RIGHT", RIGHT,   FB_NOZZLE_CENTRE, 0, 0, 3000 },
    { "TEST 5 NOZZLE L",   STAY,    FB_NOZZLE_LEFT,   0, 0, 1000 },
    { "TEST 6 NOZZLE R",   STAY,    FB_NOZZLE_RIGHT,  0, 0, 1000 },
    { "TEST 7 BUZZER",     STAY,    FB_NOZZLE_CENTRE, 1, 0,  500 },
    { "TEST 8 PUMP",       STAY,    FB_NOZZLE_CENTRE, 0, 1, 1000 }
};

static void handle_key(char k)
{
    if (k == 'B') {                             /* stop, in any state */
        enter(STOPPED);
    } else if (s_state != STOPPED) {
        return;
    } else if (k == 'A') {
        s_step = 0;
        s_fires_out = 0;
        enter(SEARCH);
    } else if (k == '#') {                      /* all fire limits up */
        if (s_adjust < 1500) s_adjust = (int16_t)(s_adjust + 100);
    } else if (k == '*') {                      /* all fire limits down */
        if (s_adjust > -500) s_adjust = (int16_t)(s_adjust - 100);
    } else if (k >= '1' && k <= '8') {
        enter(STOPPED);
        s_test = (int8_t)(k - '1');
        drive(TEST[s_test].move);
        nozzle_now(TEST[s_test].angle);
        Buzzer_Set(TEST[s_test].buzzer);
        pump(TEST[s_test].pump);
        s_action = TEST[s_test].name;
    }
}

/* ================================ States ================================ */

static void do_stopped(void)
{
    if (s_test >= 0 && passed(s_since, TEST[s_test].ms)) enter(STOPPED);
}

/* Forward, left, back, right, with a short look between the moves. At a wall
   forward and left are skipped, so it backs off and turns right, away from it. */
static void do_search(void)
{
    static const struct { Move move; uint16_t ms; } STEP[] = {
        { FORWARD, FB_FORWARD_MS },
        { LEFT,    FB_LEFT_MS    },
        { BACK,    FB_BACK_MS    },
        { RIGHT,   FB_RIGHT_MS   }
    };
    uint8_t blocked;

    if (passed(s_low_ms, 150)) { enter(GO); return; }     /* fire seen! */

    if (s_dist == FB_DIST_ERROR) {                        /* never drive blind */
        drive(STAY);
        s_action = "CHECK HC-SR04";
        s_since  = s_now;
        return;
    }
    if (!passed(s_since, FB_LOOK_MS)) { drive(STAY); return; }

    blocked = (STEP[s_step].move != BACK && s_dist <= FB_STOP_CM);
    if (blocked || passed(s_since, FB_LOOK_MS + STEP[s_step].ms)) {
        drive(STAY);
        s_since = s_now;
        s_step  = (uint8_t)((s_step + 1) % (sizeof STEP / sizeof STEP[0]));
        return;
    }
    drive(STEP[s_step].move);
}

/* Drive toward the strongest reading until the fire is near. */
static void do_go(void)
{
    nozzle_follow(0);

    if (passed(s_high_ms, FB_LOST_MS)) { enter(SEARCH); return; }

    if (!above(FB_FIRE_GONE) || !passed(s_since, FB_LOOK_MS)) {
        drive(STAY);                                      /* stand still and look */
    } else if (above(FB_FIRE_NEAR) || (s_dist != FB_DIST_ERROR && s_dist <= FB_SPRAY_CM)) {
        enter(SPRAY);
    } else if (s_dist == FB_DIST_ERROR) {
        drive(STAY);
        s_action = "CHECK HC-SR04";
    } else {
        drive(s_side);                                    /* LEFT, FORWARD or RIGHT */
    }
}

/* Spray until all three readings have dropped back to normal. */
static void do_spray(void)
{
    s_action = "WATER ON";
    nozzle_follow(1);

    if (passed(s_high_ms, FB_OUT_MS)) {
        s_out_ms = s_now;
        s_fires_out++;
        enter(SEARCH);
    } else if (passed(s_since, FB_SPRAY_MAX_MS)) {
        enter(GO);                                        /* look and aim again */
    }
}

/* ================================ Screen ================================ */

/*  FIREBOT    GO TO FIRE     title and state
    TURN LEFT                 what it is doing now
    L:1210 C: 805 R: 470      the three fire readings
    FIRE:LEFT   MAX:1210      where the fire is
    DIST: 46cm  OUT:0         distance, number of fires put out
    TEMP:22C  HUM:63%
    PUMP:OFF  NOZZLE: 55
    B=STOP                                                              */
static void text(uint8_t line, const char *s, SSD1306_COLOR color)
{
    ssd1306_SetCursor(0, (uint8_t)(line * 8));
    ssd1306_WriteString(s, Font_6x8, color);
}

static void draw(void)
{
    char t[32];
    const char *where = "NONE";
    int16_t temp, hum;

    ssd1306_Fill(Black);

    snprintf(t, sizeof t, "FIREBOT %13s", STATE_NAME[s_state]);
    text(0, t, Black);

    if (s_state == SEARCH && s_fires_out && !passed(s_out_ms, 3000)) text(1, "FIRE IS OUT", White);
    else if (s_state == STOPPED && s_test < 0) {
        snprintf(t, sizeof t, "READY  FIRE IF >%4d", FB_FIRE_SEEN + s_adjust);
        text(1, t, White);
    } else                                                           text(1, s_action, White);

    snprintf(t, sizeof t, "L:%4u C:%4u R:%4u", s_fire[FLAME_L], s_fire[FLAME_C], s_fire[FLAME_R]);
    text(2, t, White);

    if (above(FB_FIRE_SEEN)) where = (s_side == LEFT) ? "LEFT" : (s_side == RIGHT) ? "RIGHT" : "FRONT";
    snprintf(t, sizeof t, "FIRE:%-5s  MAX:%4u", where, s_max);
    text(3, t, White);

    if (s_dist == FB_DIST_ERROR)    snprintf(t, sizeof t, "DIST:%s", s_echo_stuck ? "ECHO STUCK" : "NO ECHO");
    else if (s_dist >= FB_DIST_FAR) snprintf(t, sizeof t, "DIST:FAR    OUT:%u", s_fires_out);
    else                            snprintf(t, sizeof t, "DIST:%3dcm  OUT:%u", (int)s_dist, s_fires_out);
    text(4, t, White);

    if (Climate_Get(&temp, &hum)) snprintf(t, sizeof t, "TEMP:%dC  HUM:%d%%", (int)temp, (int)hum);
    else                          snprintf(t, sizeof t, "TEMP:%s", s_dht_error);
    text(5, t, White);

    snprintf(t, sizeof t, "PUMP:%-3s  NOZZLE:%3d", s_pump ? "ON" : "OFF", (int)s_angle);
    text(6, t, White);

    text(7, (s_state == STOPPED) ? "A=START 1-8=TEST *-#+" : "B=STOP", White);
}

/* ============================ Called by main.c ========================== */

void FB_Init(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();      /* no watchdog resets while paused in Keil */
    s_now = HAL_GetTick();
    Drivers_Init();
    ssd1306_Init();
    enter(STOPPED);
}

void FB_Loop(void)
{
    static uint32_t draw_ms, led_ms;
    char k;

    HAL_IWDG_Refresh(&hiwdg);        /* if the program hangs, the chip restarts */

    Drivers_Task();
    s_now = HAL_GetTick();
    read_sensors();

    k = Keypad_Get();
    if (k) handle_key(k);

    switch (s_state) {
        case SEARCH: do_search();  break;
        case GO:     do_go();      break;
        case SPRAY:  do_spray();   break;
        default:     do_stopped(); break;
    }

    /* Not while the DHT11 is being started, because its timing is strict */
    if (passed(draw_ms, 200) && !s_dht_starting && !ssd1306_Failed()) {
        draw_ms = s_now;
        draw();
        ssd1306_UpdateScreen();
    }
    /* Screen stopped answering (loose wire, motor noise): try again every 3 s */
    if (ssd1306_Failed() && passed(draw_ms, 3000)) {
        draw_ms = s_now;
        HAL_I2C_DeInit(&hi2c1);
        HAL_I2C_Init(&hi2c1);
        ssd1306_Init();
    }

    /* LED: slow blink = stopped, fast blink = running */
    if (passed(led_ms, (s_state == STOPPED) ? 500 : 125)) {
        led_ms = s_now;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}
