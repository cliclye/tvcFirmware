#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "easytvc_safety.h"

typedef struct {
    float launch_accel_g;
    uint32_t launch_confirm_ms;
    uint32_t minimum_boost_ms;
    float burnout_axial_accel_g;
    uint32_t minimum_apogee_ms;
    uint32_t failsafe_apogee_ms;
    float main_deploy_altitude_m;
    float landed_speed_m_s;         /* must clear the noise of the estimate, or LANDED never comes */
    uint32_t landed_confirm_ms;
    /* LANDED also needs the altitude this close to the pad's (m; 0 = no altitude check) */
    float landed_max_altitude_m;
    uint32_t tvc_enable_delay_ms;
    /* In BOOST/COAST, sensors must be unhealthy this long before FAULT (0 = at once). One missed
     * IMU read must not end TVC for the rest of the flight. */
    uint32_t sensor_fault_ms;
    /* BOOST -> COAST needs the axial acceleration below burnout_axial_accel_g this long
     * (0 = one sample). One noisy sample mid-burn must not end BOOST. */
    uint32_t burnout_confirm_ms;
    /* Second way to detect a launch: this much speed gained (EasyTVCFlightInput). The timer above
     * needs every single sample over the threshold, so motor vibration, a clipped reading or a heavy
     * rocket can keep restarting it until the thrust peak is over. 0 = off. */
    float launch_speed_m_s;
    /* While the rocket is known to be still on the ground after a "launch", the flight clock (and so
     * every backup timer) stands still here. */
    uint32_t ground_clock_ms;
} EasyTVCFlightConfig;

typedef struct {
    uint32_t now_ms;
    bool sensors_healthy;
    bool physical_arm_qualified;
    bool software_arm_request;
    float acceleration_magnitude_g;
    float axial_acceleration_g;
    float altitude_m;
    float vertical_speed_m_s;
    /* An old IMU reading interrupts every confirmation window. */
    bool sample_repeated;
    bool baro_stale;
    float rotation_rate_rad_s;
    /* While armed: the upward speed gained over about the last two seconds, accelerometer only. */
    float gained_speed_m_s;
    /* flight_check.h, after launch detection: both sensors agree it never left the pad / the
     * accelerometer says it is still going up fast. */
    bool on_ground;
    bool still_climbing;
} EasyTVCFlightInput;

typedef struct {
    EasyTVCFlightState state;
    bool log_active;
    bool tvc_enabled;
    /* One-step events. They are not persistent output levels. */
    bool drogue_deploy_requested;
    bool main_deploy_requested;
    /* One step: the "launch" was a knock or someone handling the rocket, which is now at rest
     * and never left the ground. Back to ARMED. */
    bool false_launch;
    bool fault;
} EasyTVCFlightOutput;

typedef struct {
    EasyTVCFlightConfig config;
    EasyTVCFlightState state;
    uint32_t state_entered_ms;
    uint32_t launch_candidate_ms;
    uint32_t launch_ms;
    uint32_t landed_candidate_ms;
    bool launch_candidate_active;
    bool landed_candidate_active;
    bool drogue_requested;
    bool main_requested;
    bool unhealthy_active;
    uint32_t unhealthy_since_ms;
    bool launched;               /* latched at BOOST: TVC then stays on until LANDED */
    bool burnout_candidate_active;
    uint32_t burnout_candidate_ms;
} EasyTVCFlightMachine;

/* The IMU alone says "at rest": a steady 1 g and not turning. */
bool EasyTVC_FlightStill(float acceleration_magnitude_g, float rotation_rate_rad_s);

void EasyTVC_FlightInit(EasyTVCFlightMachine *machine,
                        const EasyTVCFlightConfig *config,
                        uint32_t now_ms);
EasyTVCFlightOutput EasyTVC_FlightStep(EasyTVCFlightMachine *machine,
                                       const EasyTVCFlightInput *input);
