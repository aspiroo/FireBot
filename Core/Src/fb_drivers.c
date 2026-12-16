/* fb_drivers.c - hardware drivers. Pin names (PUMP_Pin, MOT_IN1_Pin ...) are
 * the User Labels set in CubeMX, which writes them into main.h.
 *
 * TIM2 is a free-running 1 MHz counter (1 count = 1 us).
 */
#include "main.h"
#include "fb_drivers.h"
#include "firebot_config.h"

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;   /* CH1 = ENA, left motors  */
extern TIM_HandleTypeDef htim2;   /* microsecond counter     */
extern TIM_HandleTypeDef htim3;   /* CH1 = servo             */
extern TIM_HandleTypeDef htim4;   /* CH4 = ENB, right motors */

static uint16_t micros16(void) { return (uint16_t)__HAL_TIM_GET_COUNTER(&htim2); }

static void delay_us(uint16_t us)
{
    uint16_t t0 = micros16();
    while ((uint16_t)(micros16() - t0) < us) { }
}

/* ===================== Motors, servo, pump, buzzer ===================== */

static int16_t clamp1000(int16_t v)
{
    if (v > 1000)  return 1000;
    if (v < -1000) return -1000;
    return v;
}

void Motors_Set(int16_t left, int16_t right)
{
    left  = clamp1000(left);
    right = clamp1000(right);

    HAL_GPIO_WritePin(MOT_IN1_GPIO_Port, MOT_IN1_Pin, (left  > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN2_GPIO_Port, MOT_IN2_Pin, (left  < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN3_GPIO_Port, MOT_IN3_Pin, (right > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOT_IN4_GPIO_Port, MOT_IN4_Pin, (right < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)((left  < 0) ? -left  : left));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (uint32_t)((right < 0) ? -right : right));
}

void Servo_Set(uint8_t degrees)
{
    if (degrees > 180) degrees = 180;
    /* 0.5 ms = 0 deg, 2.5 ms = 180 deg */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 500u + ((uint32_t)degrees * 2000u) / 180u);
}

void Pump_Set(uint8_t on)
{
    HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Buzzer_Set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ============================ Flame sensors ============================ */

#define FLAME_SAMPLES 16
/* Filled by DMA forever: L C R L C R ... The average of 16 removes noise. */
static volatile uint16_t s_adc[3 * FLAME_SAMPLES];

void Flame_Read(uint16_t strength[3])
{
    uint8_t ch, i;
    for (ch = 0; ch < 3; ch++) {
        uint32_t sum = 0;
        for (i = 0; i < FLAME_SAMPLES; i++) sum += s_adc[3 * i + ch];
        sum /= FLAME_SAMPLES;
        strength[ch] = (uint16_t)(FB_FLAME_ACTIVE_LOW ? (4095u - sum) : sum);
    }
}

/* =============================== HC-SR04 =============================== */

#define SONAR_PERIOD_MS   60
#define SONAR_MAX_MISSES  5
#define SONAR_STUCK_MS    1000

enum { ECHO_WAIT_RISE, ECHO_WAIT_FALL, ECHO_DONE };

static volatile uint8_t  s_echo_state = ECHO_DONE;
static volatile uint16_t s_echo_t0, s_echo_us;
static volatile uint32_t s_echo_ms0, s_echo_ms;

static uint32_t s_ping_ms;
static uint32_t s_high_since;
static uint8_t  s_was_high;
static uint8_t  s_pinged;
static uint8_t  s_misses;
static int16_t  s_hist[3] = { FB_DIST_FAR, FB_DIST_FAR, FB_DIST_FAR };
static uint8_t  s_hist_i;

/* Called by the HAL on both edges of ECHO (PA5, EXTI line 5). */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint16_t now = micros16();
    if (GPIO_Pin != US_ECHO_Pin) return;

    if (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
        if (s_echo_state == ECHO_WAIT_RISE) {
            s_echo_t0    = now;
            s_echo_ms0   = HAL_GetTick();
            s_echo_state = ECHO_WAIT_FALL;
        }
    } else if (s_echo_state == ECHO_WAIT_FALL) {
        s_echo_us    = (uint16_t)(now - s_echo_t0);
        s_echo_ms    = HAL_GetTick() - s_echo_ms0;   /* TIM2 wraps at 65 ms */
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
        if (now - s_high_since > SONAR_STUCK_MS) s_misses = SONAR_MAX_MISSES;
        return;
    }
    s_was_high = 0;

    /* Result of the previous ping */
    if (s_pinged) {
        if (s_echo_state == ECHO_DONE) {
            int16_t cm = (int16_t)(s_echo_us / 58u);
            if (s_echo_ms > 30 || cm > 400) cm = FB_DIST_FAR;
            s_misses = 0;
            sonar_push(cm);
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

int16_t Distance_Cm(void)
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

/* Wait for the data line to reach a level. Returns 1 if it did in time. */
static uint8_t dht_wait(GPIO_PinState level, uint16_t timeout_us)
{
    uint16_t t0 = micros16();
    while (HAL_GPIO_ReadPin(DHT_DATA_GPIO_Port, DHT_DATA_Pin) != level) {
        if ((uint16_t)(micros16() - t0) > timeout_us) return 0;
    }
    return 1;
}

/* Reads the 40-bit answer, about 4 ms. PB11 is open-drain, so writing 1
   releases the line and the same pin can be read. */
static uint8_t dht_read(void)
{
    uint8_t d[5] = { 0, 0, 0, 0, 0 };
    uint8_t i;

    HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_SET);
    if (!dht_wait(GPIO_PIN_SET,   20)) return 0;
    if (!dht_wait(GPIO_PIN_RESET, 100)) return 0;   /* sensor answers: 80 us low  */
    if (!dht_wait(GPIO_PIN_SET,   120)) return 0;   /*                 80 us high */
    if (!dht_wait(GPIO_PIN_RESET, 120)) return 0;

    for (i = 0; i < 40; i++) {
        uint16_t t0;
        if (!dht_wait(GPIO_PIN_SET, 100)) return 0;
        t0 = micros16();
        if (!dht_wait(GPIO_PIN_RESET, 120)) return 0;
        d[i / 8] = (uint8_t)(d[i / 8] << 1);
        if ((uint16_t)(micros16() - t0) > 48) d[i / 8] |= 1;  /* 27 us = 0, 70 us = 1 */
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
            HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_RESET);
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

uint8_t Climate_Get(int16_t *temp_c, int16_t *humidity)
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

char Keypad_Get(void)
{
    char k = s_key_new;
    s_key_new = 0;
    return k;
}

/* =============================== Common ================================ */

void Drivers_Init(void)
{
    Motors_Set(0, 0);
    Pump_Set(0);
    Buzzer_Set(0);
    Servo_Set(90);

    HAL_TIM_Base_Start(&htim2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc, 3 * FLAME_SAMPLES);
}

void Drivers_Task(void)
{
    uint32_t now = HAL_GetTick();
    sonar_task(now);
    dht_task(now);
    keypad_task(now);
}
