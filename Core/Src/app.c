#include "app.h"

#include <math.h>

/* Launch seen by the speed gained (flight_fsm.h). An F15 has this rocket at 2 m/s 0.2 s after it
 * lifts off, still low on the rail. Vibration averages out in a speed. */
#define LAUNCH_SPEED_M_S       2.0f    /* a quick pick-up by hand is 1-2 m/s */
#define LAUNCH_SPEED_FADE_S    2.0f
#define LAUNCH_SPEED_DEADBAND  1.0f    /* m/s^2: a resting sensor's offset adds nothing (arming allows 0.08 g) */
#define LAUNCH_SPEED_MAX_ACCEL 40.0f   /* m/s^2, per sample: one hard knock can't add much */

static float vector_norm(const float value[3])
{
    return sqrtf(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
}

void EasyTVC_AppInit(EasyTVCApp *app, uint32_t now_ms)
{
    const EasyTVCFlightConfig flight_config = {
        .launch_accel_g = 2.5f,
        .launch_confirm_ms = 40U,
        .minimum_boost_ms = 200U,
        .burnout_axial_accel_g = 0.4f,
        .minimum_apogee_ms = 800U,
        .failsafe_apogee_ms = 8000U,
        .main_deploy_altitude_m = 200.0f,
        .landed_speed_m_s = 4.0f,         /* the estimate reads +-1.2 m/s RMS on the bench: 1 m/s for 2 s
                                           * straight almost never happened. Under the chute: ~6.5 */
        .landed_confirm_ms = 2000U,       /* TVC stays on until this: be sure it's on the ground */
        .landed_max_altitude_m = 30.0f,
        .sensor_fault_ms = EASYTVC_CONTROL_HOLD_MS,   /* same grace as the controller's hold */
        .tvc_enable_delay_ms = 80U,
        .burnout_confirm_ms = 100U,       /* one noisy low sample mid-burn is not burnout */
        .launch_speed_m_s = LAUNCH_SPEED_M_S,
        .ground_clock_ms = 2500U,         /* a real flight is 10 m up well before this */
    };
    app->flight_config = flight_config;
    app->pyro_config.pulse_ms = 500U;
    EasyTVC_FlightInit(&app->flight, &app->flight_config, now_ms);
    EasyTVC_AttitudeInit(&app->attitude, 2.0f, 0.01f);
    EasyTVC_NavInit(&app->nav, 0.0f);
    EasyTVC_ControllerReset(&app->controller);
    EasyTVC_SettingsDefault(&app->settings);
    EasyTVC_PyroSequencerInit(&app->pyro);
    EasyTVC_LogRingInit(&app->log, app->log_storage, 32U);
    app->skip_text_telemetry = false;
    app->missed_s = 0.0f;
    app->last_sample_ms = now_ms;
    app->sample_seen = false;
    app->gained_speed_m_s = 0.0f;
    EasyTVC_FlightCheckReset(&app->check);
}

bool EasyTVC_AppOnGround(const EasyTVCApp *app)
{
    return app->flight.launched && EasyTVC_FlightCheckOnGround(&app->check);
}

bool EasyTVC_AppApplySettings(EasyTVCApp *app, const EasyTVCSettings *settings, bool physical_arm)
{
    if (physical_arm || app->flight.state != EASYTVC_FLIGHT_IDLE ||
        !EasyTVC_SettingsValid(settings)) return false;
    app->settings = *settings;
    EasyTVC_ControllerReset(&app->controller);
    return true;
}

EasyTVCAppOutput EasyTVC_AppStep(EasyTVCApp *app, const EasyTVCAppInput *input)
{
    EasyTVCAppOutput output;
    const float gravity = 9.80665f;

    bool healthy = input->sensors_healthy && input->sensor_age_ms <= 20U &&
        isfinite(input->dt_s) && input->dt_s > 0.0f && input->dt_s <= 0.02f &&
        isfinite(input->baro_altitude_m) && fabsf(input->baro_altitude_m) < 100000.0f;
    for (unsigned i = 0; i < 3; ++i) {
        healthy = healthy && isfinite(input->gyro_rad_s[i]) &&
            fabsf(input->gyro_rad_s[i]) <= 35.0f && isfinite(input->accel_m_s2[i]) &&
            fabsf(input->accel_m_s2[i]) <= 235.36f;
    }

    /* In the board loop only a successful read has age zero. Check before updating
     * either estimator. A duplicate or older timestamp cannot supply new evidence. */
    const uint32_t sample_ms = input->now_ms - input->sensor_age_ms;
    const uint32_t elapsed = sample_ms - app->last_sample_ms;
    const bool repeated = input->sensor_age_ms != 0U ||
                          (app->sample_seen && (elapsed == 0U || elapsed > INT32_MAX));
    if (!repeated) {
        app->last_sample_ms = sample_ms;
        app->sample_seen = true;
    }
    float climb_accel = 0.0f;             /* along world vertical, gravity taken out */
    float check_dt_s = input->dt_s;
    if (healthy && !repeated) {
        /* after a gap, this sample's rate stands in for the time that was skipped (50 ms at most) */
        const float dt_s = check_dt_s = fminf(input->dt_s + app->missed_s, 0.05f);
        app->missed_s = 0.0f;
        EasyTVC_AttitudeUpdate(&app->attitude, input->gyro_rad_s, input->accel_m_s2,
            input->accel_is_gravity_reference && app->flight.state <= EASYTVC_FLIGHT_ARMED &&
            fabsf(vector_norm(input->accel_m_s2) - gravity) < gravity * 0.15f, dt_s);
        const EasyTVCQuaternion q = app->attitude.orientation;
        /* Body +Z is noseward; rotate specific force into world vertical. */
        const float vertical_accel =
            2.0f * (q.x * q.z - q.w * q.y) * input->accel_m_s2[0] +
            2.0f * (q.w * q.x + q.y * q.z) * input->accel_m_s2[1] +
            (q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z) * input->accel_m_s2[2];
        climb_accel = vertical_accel - gravity;
        EasyTVC_NavUpdate(&app->nav, input->baro_altitude_m, !input->baro_stale,
                         climb_accel, dt_s);
    } else if (isfinite(input->dt_s) && input->dt_s > 0.0f) {
        app->missed_s = fminf(app->missed_s + input->dt_s, 0.05f);
    }

    const float accel_g = healthy ? vector_norm(input->accel_m_s2) / gravity : 0.0f;
    const float rotation_rad_s = healthy ? vector_norm(input->gyro_rad_s) : 0.0f;
    if (app->flight.launched) {
        EasyTVC_FlightCheckStep(&app->check, check_dt_s, healthy && !repeated, climb_accel,
                                EasyTVC_FlightStill(accel_g, rotation_rad_s), accel_g < 0.5f,
                                !input->baro_stale, app->nav.altitude_m);
    } else {
        EasyTVC_FlightCheckReset(&app->check);
    }
    if (app->flight.state != EASYTVC_FLIGHT_ARMED) {
        app->gained_speed_m_s = 0.0f;
    } else if (healthy && !repeated) {
        const float gain = fabsf(climb_accel) < LAUNCH_SPEED_DEADBAND ? 0.0f
            : fmaxf(-LAUNCH_SPEED_MAX_ACCEL, fminf(LAUNCH_SPEED_MAX_ACCEL, climb_accel));
        app->gained_speed_m_s += (gain - app->gained_speed_m_s / LAUNCH_SPEED_FADE_S) * check_dt_s;
    }

    const EasyTVCFlightInput flight_input = {
        .gained_speed_m_s = app->gained_speed_m_s,
        .on_ground = EasyTVC_AppOnGround(app),
        .still_climbing = app->flight.launched && EasyTVC_FlightCheckClimbing(&app->check),
        .sample_repeated = repeated,
        .baro_stale = input->baro_stale,
        .rotation_rate_rad_s = rotation_rad_s,
        .now_ms = input->now_ms,
        .sensors_healthy = healthy,
        .physical_arm_qualified = input->physical_arm_qualified,
        .software_arm_request = input->software_arm_request,
        .acceleration_magnitude_g = accel_g,
        .axial_acceleration_g = healthy ? input->accel_m_s2[2] / gravity : 0.0f,
        .altitude_m = app->nav.altitude_m,
        .vertical_speed_m_s = app->nav.vertical_speed_m_s,
    };

    output.flight = EasyTVC_FlightStep(&app->flight, &flight_input);
    output.euler = EasyTVC_AttitudeEuler(&app->attitude);
    output.nav = app->nav;
    output.control = EasyTVC_ControllerStep(&app->controller, &app->settings,
        &app->attitude.orientation, input->now_ms, sample_ms,
        input->dt_s, healthy && !repeated, input->physical_arm_qualified, output.flight.tvc_enabled);
    /* A controller problem (lost data, past the tilt limit) no longer ends the flight in FAULT:
     * TVC keeps going and the parachute logic is untouched. It's reported in output.control.fault. */
    output.flight.tvc_enabled = output.control.enabled;
    output.tvc.pitch_command = output.control.command[0];
    output.tvc.yaw_command = output.control.command[1];
    output.pyro = EasyTVC_PyroSequencerStep(&app->pyro,
                                            &app->pyro_config,
                                            output.flight.state,
                                            input->physical_arm_qualified,
                                            output.flight.drogue_deploy_requested,
                                            output.flight.main_deploy_requested,
                                            input->now_ms);

    if (output.flight.log_active) {
        EasyTVCLogRecord record = {
            .timestamp_ms = input->now_ms,
            .acceleration_m_s2 = {
                input->accel_m_s2[0],
                input->accel_m_s2[1],
                input->accel_m_s2[2],
            },
            .gyro_rad_s = {
                input->gyro_rad_s[0],
                input->gyro_rad_s[1],
                input->gyro_rad_s[2],
            },
            .altitude_m = app->nav.altitude_m,
            .vertical_speed_m_s = app->nav.vertical_speed_m_s,
            .state = (uint8_t)output.flight.state,
            .flags = (uint8_t)((output.flight.tvc_enabled ? 1U : 0U) |
                               (output.pyro.request_drogue_output ? 2U : 0U) |
                               (output.pyro.request_main_output ? 4U : 0U)),
        };
        EasyTVC_LogRingAppend(&app->log, &record);
    }

    if (app->skip_text_telemetry) {
        output.telemetry[0] = '\0';
        return output;
    }
    const EasyTVCTelemetrySample sample = {
        .now_ms = input->now_ms,
        .state = output.flight.state,
        .roll_rad = output.euler.roll_rad,
        .pitch_rad = output.euler.pitch_rad,
        .yaw_rad = output.euler.yaw_rad,
        .altitude_m = app->nav.altitude_m,
        .vertical_speed_m_s = app->nav.vertical_speed_m_s,
        .pitch_command = output.tvc.pitch_command,
        .yaw_command = output.tvc.yaw_command,
        .tvc_enabled = output.flight.tvc_enabled,
        .physical_arm_qualified = input->physical_arm_qualified,
        .pyro_lock_active = !EASYTVC_PYRO_OUTPUTS_COMPILED_IN,
    };
    EasyTVC_TelemetryFormat(&sample, output.telemetry, sizeof(output.telemetry));
    return output;
}
