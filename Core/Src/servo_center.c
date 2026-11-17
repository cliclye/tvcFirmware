#include "board_pins.h"
#include "stm32f4xx.h"
#include "gpio_init.h"
#include "pwm_driver.h"
#include "vehicle_config.h"

/*
 * easytvc_center: holds every servo at its centre and does nothing else, for fitting horns and
 * linkages with the servos at a known position.
 *
 *   - TVC servo A and B: their centre pulse from vehicle_config.h (SERVO_x_CENTER_US).
 *   - The other two headers: 1500 us, so a servo plugged into ANY header is centred.
 *   - Power-up: LEDs red, green, blue, then GREEN solid = holding centre, BLUE blinks. Silent.
 *
 * No sensors, no SD card, no radio, no arming, no pyro output. The servos never move.
 */

#define CENTER_US 1500U

#if EASYTVC_SERVO_A_CHANNEL < 1 || EASYTVC_SERVO_A_CHANNEL > 4 || EASYTVC_SERVO_B_CHANNEL < 1 || EASYTVC_SERVO_B_CHANNEL > 4
#error "servo channels are 1..4"
#endif

static void hold_centre(void)
{
    for (uint8_t channel = 1; channel <= 4U; ++channel) {
        uint16_t pulse = CENTER_US;
        if (channel == EASYTVC_SERVO_A_CHANNEL) pulse = EASYTVC_SERVO_A_CENTER_US;
        if (channel == EASYTVC_SERVO_B_CHANNEL) pulse = EASYTVC_SERVO_B_CENTER_US;
        EasyTVC_PWM_SetChannel(channel, pulse);
    }
}

int main(void)
{
    if (!STM32_SystemInit()) {
        EasyTVC_GPIO_HaltClockFault();
    }
    EasyTVC_GPIO_Init();
    EasyTVC_PWM_Init();       /* every channel starts at 1500 us */
    hold_centre();

    for (uint8_t led = 3; led-- > 0;) {                   /* red, green, blue: the LEDs work */
        EasyTVC_GPIO_LedSet(led, true);
        STM32_DelayMilliseconds(250U);
        EasyTVC_GPIO_LedSet(led, false);
    }

    STM32_WatchdogStart();
    for (;;) {
        STM32_WatchdogFeed();
        hold_centre();                                    /* re-asserted every pass, cheap and harmless */
        const uint32_t now_ms = STM32_Millis();
        EasyTVC_GPIO_LedSet(1, true);                     /* green: holding centre */
        EasyTVC_GPIO_LedSet(0, (now_ms % 1000U) < 500U);  /* blue: alive */
        EasyTVC_GPIO_LedSet(2, false);
        STM32_DelayMilliseconds(5U);
    }
}
