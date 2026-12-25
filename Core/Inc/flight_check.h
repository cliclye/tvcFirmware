#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Did the rocket really leave the pad? Gathered from the moment launch is detected.
 *
 * A knock on the stand, or someone grabbing an armed rocket, can look like a launch for 40 ms.
 * It can't put the rocket 10 m up. Two independent witnesses are asked:
 *   - the altitude estimate (barometer), and
 *   - the accelerometer alone, integrated along world vertical, with no barometer in it.
 *
 * On the ground = the accelerometer is healthy and saw no climb, and the barometer saw none
 * either. Either one seeing the climb counts as flying, for good. If too many IMU samples were
 * lost to tell, that also counts as flying: a sensor fault must never keep the parachute in.
 *
 * The barometer needs longer to convince when the accelerometer feels no flight: it never saw the
 * rocket pick up speed, and there is no weightless coast right now either. Pulling the two halves of
 * a rocket apart sucks air out of the electronics bay, which reads as tens of metres up for as long
 * as the pull lasts, and that is just when someone holds it.
 *
 * Still climbing = the accelerometer's veto on an apogee seen by the barometer alone. A booster
 * motor vents forward at burnout, and a puff of pressure in the electronics bay looks like a
 * sudden fall: without the veto the parachute came out at burnout, at full speed.
 */
#define EASYTVC_FLIGHT_CHECK_BARO_M      10.0f   /* well above pad noise and gusts on the static ports */
#define EASYTVC_FLIGHT_CHECK_BARO_S      0.25f   /* ... for this long */
#define EASYTVC_FLIGHT_CHECK_BARO_ONLY_S 2.0f    /* ... or this long if the accelerometer disagrees */
#define EASYTVC_FLIGHT_CHECK_FAST_M_S    5.0f    /* it agrees once it saw this speed (that same offset: 3 m/s) */
#define EASYTVC_FLIGHT_CHECK_COAST_S     0.3f    /* ... or while it has been weightless this long */
#define EASYTVC_FLIGHT_CHECK_ACCEL_M     15.0f   /* well above the drift of a 50 mg offset (9 m in 6 s) */
#define EASYTVC_FLIGHT_CHECK_WINDOW_S    6.0f    /* that drift grows with time: listen this long only */
#define EASYTVC_FLIGHT_CHECK_STILL_S     0.2f    /* at rest this long: start listening again from zero */
#define EASYTVC_FLIGHT_CHECK_MAX_LOST_S  0.2f
#define EASYTVC_FLIGHT_CHECK_CLIMB_M_S   6.0f

typedef struct {
    float speed_m_s, height_m;   /* accelerometer only */
    float time_s;                /* ... over this long */
    float lost_s;                /* ... of which without a usable IMU sample */
    float still_s;
    float high_s;
    float weightless_s;
    bool fast;                   /* the accelerometer saw the rocket pick up speed (latched) */
    bool left_ground;            /* latched */
} EasyTVCFlightCheck;

/* While there is no launch. */
void EasyTVC_FlightCheckReset(EasyTVCFlightCheck *check);

/* Every tick after launch detection. `vertical_accel_m_s2` (gravity taken out), `still` (1 g and
 * not turning) and `weightless` (nearly 0 g) count when `imu_ok`; `altitude_m` above the pad when
 * `baro_ok`. */
void EasyTVC_FlightCheckStep(EasyTVCFlightCheck *check, float dt_s, bool imu_ok, float vertical_accel_m_s2,
                             bool still, bool weightless, bool baro_ok, float altitude_m);

bool EasyTVC_FlightCheckOnGround(const EasyTVCFlightCheck *check);
bool EasyTVC_FlightCheckClimbing(const EasyTVCFlightCheck *check);
