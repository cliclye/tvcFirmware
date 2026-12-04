#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "easytvc_safety.h"

/*
 * One firmware, several jobs. The mode is RAM-only and chosen from the ground link (MODE n).
 *
 *   FLIGHT     what every power-up starts in (flight image): arms itself on the pad, flies.
 *   BENCH      never arms. The gimbal follows the board's tilt, to check servo directions by hand.
 *   CENTER     never arms. Both TVC servos hold their centre, for fitting horns and linkages.
 *   SERVOTEST  never arms. Loops X sweeps, Y sweeps, circles and diagonals (EasyTVC_ServoPatternAt).
 *
 * The rule that keeps this safe: the link can only take the board OUT of FLIGHT, never into it.
 *   - A mode change is accepted only in IDLE, not armed, and not after an abnormal reset.
 *   - FLIGHT -> any test mode, and test mode -> test mode: allowed.
 *   - Any test mode -> FLIGHT: refused ("POWER_CYCLE"). Only a power cycle returns to FLIGHT.
 * So nothing sent over the radio can make the rocket able to arm, and what flies is always decided
 * at power-up. Losing the link changes nothing: the mode stays as it is.
 */
typedef enum {
    EASYTVC_RUN_FLIGHT = 0,
    EASYTVC_RUN_BENCH = 1,
    EASYTVC_RUN_CENTER = 2,
    EASYTVC_RUN_SERVOTEST = 3,
    EASYTVC_RUN_MODE_COUNT
} EasyTVCRunMode;

/* Handle MODE "<n>". Returns true and updates *mode when accepted (also when it is already the
 * current mode); false with an error token otherwise: PAYLOAD, NOT_IDLE, ARMED, RECOVERY, POWER_CYCLE. */
bool EasyTVC_RunModeRequest(EasyTVCRunMode *mode, const char *payload, EasyTVCFlightState state,
                            bool armed, bool recovery, const char **error);

/* The `image` number the ground sees in SYS (0 flight, 1 bench, 2 sensor test, 3 pyro bench,
 * 4 servo centre, 5 servo test). */
uint8_t EasyTVC_RunModeImage(EasyTVCRunMode mode, bool pyro_outputs_live);

const char *EasyTVC_RunModeEvent(EasyTVCRunMode mode);

/*
 * Servo test pattern: where the gimbal should be `elapsed_ms` after the pattern started, as
 * -1..+1 of travel on X (servo A) and Y (servo B). Repeats forever; no jumps anywhere.
 *   X sweeps x5, Y sweeps x5 (full travel), circle x3 each way, diagonal x4, other diagonal x4.
 * Circle and diagonals use EASYTVC_PATTERN_COMBINED of each axis, so the combined tilt never
 * exceeds what one axis alone does (the mount has a round hard stop).
 */
#define EASYTVC_PATTERN_COMBINED 0.70f
#define EASYTVC_PATTERN_SWEEP_MS 1600U
#define EASYTVC_PATTERN_LAP_MS   2400U
uint32_t EasyTVC_ServoPatternPeriodMs(void);
void EasyTVC_ServoPatternAt(uint32_t elapsed_ms, float *x, float *y);
