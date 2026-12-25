#include "flight_check.h"

#include <math.h>

void EasyTVC_FlightCheckReset(EasyTVCFlightCheck *check)
{
    *check = (EasyTVCFlightCheck){0};
}

static bool accel_trusted(const EasyTVCFlightCheck *check)
{
    return check->lost_s <= EASYTVC_FLIGHT_CHECK_MAX_LOST_S;
}

static bool in_window(const EasyTVCFlightCheck *check)
{
    return check->time_s <= EASYTVC_FLIGHT_CHECK_WINDOW_S;
}

void EasyTVC_FlightCheckStep(EasyTVCFlightCheck *check, float dt_s, bool imu_ok, float vertical_accel_m_s2,
                             bool still, bool weightless, bool baro_ok, float altitude_m)
{
    if (!isfinite(dt_s) || dt_s <= 0.0f) {
        return;
    }
    imu_ok = imu_ok && isfinite(vertical_accel_m_s2);
    check->weightless_s = imu_ok && weightless ? check->weightless_s + dt_s : 0.0f;
    if (!baro_ok || !(altitude_m >= EASYTVC_FLIGHT_CHECK_BARO_M)) {
        check->high_s = 0.0f;
    } else {
        const bool disagree = accel_trusted(check) && !check->fast &&
                              check->weightless_s < EASYTVC_FLIGHT_CHECK_COAST_S;
        check->high_s += dt_s;
        check->left_ground = check->left_ground ||
            check->high_s >= (disagree ? EASYTVC_FLIGHT_CHECK_BARO_ONLY_S : EASYTVC_FLIGHT_CHECK_BARO_S);
    }

    check->still_s = imu_ok && still ? check->still_s + dt_s : 0.0f;
    if (check->still_s >= EASYTVC_FLIGHT_CHECK_STILL_S && !check->left_ground) {
        /* sitting still on the ground: whatever moved it is over, and so is the drift so far */
        check->speed_m_s = check->height_m = check->time_s = check->lost_s = 0.0f;
        check->fast = false;
        return;
    }
    if (!in_window(check)) {
        return;
    }
    check->time_s += dt_s;
    if (!imu_ok) {
        check->lost_s += dt_s;
        return;
    }
    check->speed_m_s += vertical_accel_m_s2 * dt_s;
    check->height_m += check->speed_m_s * dt_s;
    check->fast = check->fast || check->speed_m_s >= EASYTVC_FLIGHT_CHECK_FAST_M_S;
    if (accel_trusted(check) && check->height_m >= EASYTVC_FLIGHT_CHECK_ACCEL_M) {
        check->left_ground = true;
    }
}

bool EasyTVC_FlightCheckOnGround(const EasyTVCFlightCheck *check)
{
    return !check->left_ground && accel_trusted(check);
}

bool EasyTVC_FlightCheckClimbing(const EasyTVCFlightCheck *check)
{
    return in_window(check) && accel_trusted(check) && check->speed_m_s > EASYTVC_FLIGHT_CHECK_CLIMB_M_S;
}
