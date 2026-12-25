#pragma once

#include "attitude.h"
#include "easytvc_safety.h"
#include "flight_check.h"
#include "flight_fsm.h"
#include "logger.h"
#include "nav.h"
#include "pyro_seq.h"
#include "telemetry.h"
#include "controller.h"

/* The two TVC commands (-1..1, body X / Y) as sent to telemetry. */
typedef struct {
    float pitch_command;
    float yaw_command;
} EasyTVCTvcOutput;

typedef struct {
    float gyro_rad_s[3];
    float accel_m_s2[3];
    float baro_altitude_m;
    bool sensors_healthy;
    bool physical_arm_qualified;
    bool software_arm_request;
    bool accel_is_gravity_reference;
    uint32_t now_ms;
    /* Age of the last complete, valid sensor sample, supplied by the driver. */
    uint32_t sensor_age_ms;
    float dt_s;
    /* The barometer reading is old (a failed read): the altitude filter runs on the accelerometer
     * alone until it is back. False = use baro_altitude_m. */
    bool baro_stale;
} EasyTVCAppInput;

typedef struct {
    EasyTVCFlightOutput flight;
    EasyTVCTvcOutput tvc;
    EasyTVCControlOutput control;
    EasyTVCPyroCommand pyro;
    EasyTVCEulerAngles euler;
    EasyTVCNavFilter nav;
    char telemetry[160];
} EasyTVCAppOutput;

typedef struct {
    EasyTVCFlightMachine flight;
    EasyTVCAttitudeFilter attitude;
    EasyTVCNavFilter nav;
    EasyTVCController controller;
    EasyTVCSettings settings;
    EasyTVCPyroSequencer pyro;
    EasyTVCLogRing log;
    EasyTVCLogRecord log_storage[32];
    EasyTVCFlightConfig flight_config;
    EasyTVCPyroConfig pyro_config;
    /* The firmware sends E1 frames instead of output.telemetry: set this to skip formatting it
     * every tick (output.telemetry is then empty). The host sims leave it false. */
    bool skip_text_telemetry;
    /* Time not yet integrated into the attitude because the samples were unusable (IMU dropout):
     * added to the next good sample's step, so a gap doesn't lose the rotation that happened in it. */
    float missed_s;
    /* While armed: upward speed gained over about the last two seconds, accelerometer only. */
    float gained_speed_m_s;
    /* After launch detection: did it really leave the pad, and is it still climbing? */
    EasyTVCFlightCheck check;
    /* Last fresh IMU timestamp. Replays cannot move this watermark backwards. */
    uint32_t last_sample_ms;
    bool sample_seen;
} EasyTVCApp;

void EasyTVC_AppInit(EasyTVCApp *app, uint32_t now_ms);
/* Launch was "detected", but both sensors agree the rocket never left the pad (flight_check.h). */
bool EasyTVC_AppOnGround(const EasyTVCApp *app);
bool EasyTVC_AppApplySettings(EasyTVCApp *app, const EasyTVCSettings *settings, bool physical_arm);
EasyTVCAppOutput EasyTVC_AppStep(EasyTVCApp *app, const EasyTVCAppInput *input);
