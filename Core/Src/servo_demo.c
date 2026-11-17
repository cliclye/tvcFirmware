#include <math.h>
#include <stdbool.h>
#include "board_pins.h"
#include "stm32f4xx.h"
#include "gpio_init.h"
#include "pwm_driver.h"
#include "vehicle_config.h"

/*
 * easytvc_servotest: moves the two TVC servos through a demo pattern until power is removed.
 * Silent. No sensors, no SD card, no radio, no arming, no pyro output.
 *
 *   1. X axis (servo A): 5 sweeps, full minus to full plus (the SERVO_A_MIN/MAX limits).
 *   2. Y axis (servo B): the same.
 *   3. Circle: X and Y a quarter turn apart, so the engine mount traces a circle (3 laps each way).
 *   4. Diagonals: X and Y together, then X against Y (4 sweeps each).
 *   5. Back to 1, forever.
 *
 * Axis sweeps use the full min..max range. Circle and diagonals use 70 % of it on each axis, so
 * the combined tilt never goes past what one axis alone does (the mount has a round hard stop).
 * The other two headers are held at 1500 us.
 */

#if EASYTVC_SERVO_A_CHANNEL < 1 || EASYTVC_SERVO_A_CHANNEL > 4 || EASYTVC_SERVO_B_CHANNEL < 1 || EASYTVC_SERVO_B_CHANNEL > 4
#error "servo channels are 1..4"
#endif

#define STEP_MS     10U
#define TWO_PI_F    6.2831853f
#define SWEEP_MS    1600U     /* one minus-to-plus-to-minus sweep */
#define LAP_MS      2400U
#define COMBINED    0.70f

static float g_x, g_y;        /* last commanded position, -1..+1 */

static uint16_t pulse_for(float u, uint16_t min_us, uint16_t center_us, uint16_t max_us)
{
    if (u > 1.0f) u = 1.0f;
    if (u < -1.0f) u = -1.0f;
    const float span = (u >= 0.0f) ? (float)(max_us - center_us) : (float)(center_us - min_us);
    return (uint16_t)((float)center_us + u * span + 0.5f);
}

static void drive(float x, float y)
{
    g_x = x; g_y = y;
    for (uint8_t channel = 1; channel <= 4U; ++channel) {
        uint16_t pulse = 1500U;
        if (channel == EASYTVC_SERVO_A_CHANNEL)
            pulse = pulse_for(x, EASYTVC_SERVO_A_MIN_US, EASYTVC_SERVO_A_CENTER_US, EASYTVC_SERVO_A_MAX_US);
        if (channel == EASYTVC_SERVO_B_CHANNEL)
            pulse = pulse_for(y, EASYTVC_SERVO_B_MIN_US, EASYTVC_SERVO_B_CENTER_US, EASYTVC_SERVO_B_MAX_US);
        EasyTVC_PWM_SetChannel(channel, pulse);
    }
}

static void tick(void)
{
    STM32_WatchdogFeed();
    const uint32_t now_ms = STM32_Millis();
    EasyTVC_GPIO_LedSet(1, true);                     /* green: running the test */
    EasyTVC_GPIO_LedSet(0, (now_ms % 500U) < 250U);   /* blue: blinks 2 Hz, alive */
    EasyTVC_GPIO_LedSet(2, false);
    STM32_DelayMilliseconds(STEP_MS);
}

/* Straight-line move from where the servos are to (x, y), no jumps. */
static void glide_to(float x, float y, uint32_t ms)
{
    const float x0 = g_x, y0 = g_y;
    const uint32_t steps = ms / STEP_MS;
    for (uint32_t i = 1; i <= steps; ++i) {
        const float k = (float)i / (float)steps;
        drive(x0 + (x - x0) * k, y0 + (y - y0) * k);
        tick();
    }
}

typedef enum { PAT_X, PAT_Y, PAT_CIRCLE, PAT_CIRCLE_REV, PAT_DIAG_UP, PAT_DIAG_DOWN } Pattern;

static void pattern_at(Pattern p, float phase, float *x, float *y)
{
    const float s = sinf(phase), c = cosf(phase);
    switch (p) {
    case PAT_X:          *x = s;               *y = 0.0f;            break;
    case PAT_Y:          *x = 0.0f;            *y = s;               break;
    case PAT_CIRCLE:     *x = COMBINED * s;    *y = COMBINED * c;    break;
    case PAT_CIRCLE_REV: *x = COMBINED * c;    *y = COMBINED * s;    break;   /* the other way round */
    case PAT_DIAG_UP:    *x = COMBINED * s;    *y = COMBINED * s;    break;
    default:             *x = COMBINED * s;    *y = -COMBINED * s;   break;
    }
}

static void play(Pattern p, uint32_t cycles, uint32_t cycle_ms)
{
    float x, y;
    pattern_at(p, 0.0f, &x, &y);
    glide_to(x, y, 500U);                              /* get to the start without a jump */
    const uint32_t steps = cycles * cycle_ms / STEP_MS;
    for (uint32_t i = 1; i <= steps; ++i) {
        pattern_at(p, TWO_PI_F * (float)i * (float)STEP_MS / (float)cycle_ms, &x, &y);
        drive(x, y);
        tick();
    }
    glide_to(0.0f, 0.0f, 400U);
    for (uint32_t i = 0; i < 300U / STEP_MS; ++i) tick();   /* short pause at centre */
}

int main(void)
{
    if (!STM32_SystemInit()) {
        EasyTVC_GPIO_HaltClockFault();
    }
    EasyTVC_GPIO_Init();
    EasyTVC_PWM_Init();
    drive(0.0f, 0.0f);

    for (uint8_t led = 3; led-- > 0;) {                   /* red, green, blue: the LEDs work */
        EasyTVC_GPIO_LedSet(led, true);
        STM32_DelayMilliseconds(250U);
        EasyTVC_GPIO_LedSet(led, false);
    }
    STM32_WatchdogStart();
    for (uint32_t i = 0; i < 1000U / STEP_MS; ++i) tick();  /* 1 s at centre before the first move */

    for (;;) {
        play(PAT_X, 5U, SWEEP_MS);
        play(PAT_Y, 5U, SWEEP_MS);
        play(PAT_CIRCLE, 3U, LAP_MS);
        play(PAT_CIRCLE_REV, 3U, LAP_MS);
        play(PAT_DIAG_UP, 4U, SWEEP_MS);
        play(PAT_DIAG_DOWN, 4U, SWEEP_MS);
    }
}
