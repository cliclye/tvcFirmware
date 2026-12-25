#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "app.h"
#include "controller.h"
#include "attitude.h"
#include "bme280.h"
#include "bmi088.h"
#include "easytvc_safety.h"
#include "flight_fsm.h"
#include "logger.h"
#include "nav.h"
#include "pad_arm.h"
#include "pid.h"
#include "pyro_seq.h"
#include "telemetry.h"
#include "text_line.h"

static EasyTVCFlightConfig test_config(void)
{
    return (EasyTVCFlightConfig){
        .launch_accel_g = 2.0f,
        .launch_confirm_ms = 50U,
        .minimum_boost_ms = 200U,
        .burnout_axial_accel_g = 0.5f,
        .minimum_apogee_ms = 800U,
        .failsafe_apogee_ms = 4000U,
        .main_deploy_altitude_m = 250.0f,
        .landed_speed_m_s = 0.5f,
        .landed_confirm_ms = 500U,
        .tvc_enable_delay_ms = 100U,
    };
}

static EasyTVCFlightInput healthy_input(uint32_t now_ms)
{
    return (EasyTVCFlightInput){
        .now_ms = now_ms,
        .sensors_healthy = true,
        .physical_arm_qualified = true,
        .software_arm_request = true,
        .acceleration_magnitude_g = 1.0f,
        .axial_acceleration_g = 1.0f,
        .altitude_m = 500.0f,
        .vertical_speed_m_s = 50.0f,
    };
}

static void test_flight_machine(void)
{
    EasyTVCFlightMachine machine;
    const EasyTVCFlightConfig config = test_config();
    EasyTVC_FlightInit(&machine, &config, 0U);

    EasyTVCFlightInput input = healthy_input(0U);
    input.physical_arm_qualified = false;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_IDLE);

    input = healthy_input(1U);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);

    input = healthy_input(10U);
    input.axial_acceleration_g = input.acceleration_magnitude_g = 3.0f;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    input.now_ms = 61U;
    EasyTVCFlightOutput output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_BOOST);
    assert(!output.tvc_enabled);

    input.now_ms = 161U;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.tvc_enabled);

    input.now_ms = 300U;
    input.axial_acceleration_g = input.acceleration_magnitude_g = 0.2f;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_COAST && output.tvc_enabled);   /* burnout does not stop TVC */

    input.now_ms = 900U;
    input.vertical_speed_m_s = -1.0f;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_APOGEE);
    assert(output.drogue_deploy_requested);
    assert(!output.main_deploy_requested);

    input.now_ms = 901U;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_DESCENT);
    assert(!output.drogue_deploy_requested);

    input.now_ms = 902U;
    input.altitude_m = 249.0f;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.main_deploy_requested);
    assert(!output.drogue_deploy_requested);

    input.now_ms = 1402U;
    input.axial_acceleration_g = input.acceleration_magnitude_g = 1.0f;
    input.vertical_speed_m_s = 0.1f;
    input.altitude_m = 1.0f;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_DESCENT && output.tvc_enabled);   /* TVC on all the way down */
    input.now_ms = 1902U;
    output = EasyTVC_FlightStep(&machine, &input);
    assert(output.state == EASYTVC_FLIGHT_LANDED && !output.tvc_enabled);   /* off only once landed */
}

/* LANDED (and so TVC off) needs slow AND near the pad's altitude when landed_max_altitude_m is set */
static void test_landed_needs_low_altitude(void)
{
    EasyTVCFlightMachine m;
    EasyTVCFlightConfig config = test_config();
    config.landed_max_altitude_m = 30.0f;
    EasyTVC_FlightInit(&m, &config, 0U);
    m.state = EASYTVC_FLIGHT_DESCENT; m.launched = true;
    EasyTVCFlightInput in = healthy_input(1000U);
    in.vertical_speed_m_s = 0.0f; in.altitude_m = 80.0f;        /* hanging still, high up (apogee-ish) */
    for (uint32_t t = 1000U; t <= 4000U; t += 100U) { in.now_ms = t; assert(EasyTVC_FlightStep(&m, &in).tvc_enabled); }
    in.altitude_m = 2.0f;
    EasyTVCFlightOutput o = {0};
    for (uint32_t t = 4100U; t <= 4700U; t += 100U) { in.now_ms = t; o = EasyTVC_FlightStep(&m, &in); }
    assert(o.state == EASYTVC_FLIGHT_LANDED && !o.tvc_enabled);
}

static void test_fault_on_unhealthy_sensors(void)
{
    EasyTVCFlightMachine machine;
    const EasyTVCFlightConfig config = test_config();
    EasyTVC_FlightInit(&machine, &config, 0U);
    EasyTVCFlightInput input = healthy_input(1U);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    /* On the pad a bad sample disarms; it must re-qualify instead of latching FAULT. */
    input.now_ms = 2U;
    input.sensors_healthy = false;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_IDLE);
    input = healthy_input(3U);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);

    /* In flight, with no grace time configured, it is a FAULT at once. */
    input = healthy_input(10U);
    input.axial_acceleration_g = input.acceleration_magnitude_g = 3.0f;
    (void)EasyTVC_FlightStep(&machine, &input);
    input.now_ms = 61U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 62U;
    input.sensors_healthy = false;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_FAULT);

    /* With a grace time, one bad sample in flight is ridden through; a lasting one is a FAULT. */
    EasyTVCFlightConfig graced = test_config();
    graced.sensor_fault_ms = 100U;
    EasyTVC_FlightInit(&machine, &graced, 0U);
    input = healthy_input(1U);
    (void)EasyTVC_FlightStep(&machine, &input);
    input = healthy_input(10U);
    input.axial_acceleration_g = input.acceleration_magnitude_g = 3.0f;
    (void)EasyTVC_FlightStep(&machine, &input);
    input.now_ms = 61U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 62U;
    input.sensors_healthy = false;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 67U;
    input.sensors_healthy = true;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.sensors_healthy = false;
    for (input.now_ms = 70U; input.now_ms < 170U; input.now_ms += 5U)
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 170U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_FAULT);
}

static void test_pid(void)
{
    const EasyTVCPidConfig config = {
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .integrator_limit = 1.0f,
        .output_limit = 5.0f,
        .output_rate_limit = 10.0f,
    };
    EasyTVCPid pid;
    EasyTVC_PidReset(&pid);
    assert(fabsf(EasyTVC_PidUpdate(&pid, &config, 10.0f, 0.0f, 0.01f) - 0.1f) < 0.0001f);
    assert(fabsf(EasyTVC_PidUpdate(&pid, &config, 10.0f, 0.0f, 0.01f) - 0.2f) < 0.0001f);
}

static void test_attitude(void)
{
    EasyTVCAttitudeFilter filter;
    EasyTVC_AttitudeInit(&filter, 1.0f, 0.0f);
    const float gyro[3] = {0.0f, 0.0f, 1.0f};
    const float accel[3] = {0.0f, 0.0f, 9.80665f};
    for (int index = 0; index < 100; ++index) {
        EasyTVC_AttitudeUpdate(&filter, gyro, accel, false, 0.01f);
    }
    const EasyTVCEulerAngles angles = EasyTVC_AttitudeEuler(&filter);
    assert(fabsf(angles.yaw_rad - 1.0f) < 0.02f);
    assert(fabsf(filter.orientation.w * filter.orientation.w +
                 filter.orientation.x * filter.orientation.x +
                 filter.orientation.y * filter.orientation.y +
                 filter.orientation.z * filter.orientation.z - 1.0f) < 0.001f);
}

static void test_logger(void)
{
    EasyTVCLogRecord storage[2];
    EasyTVCLogRing ring;
    EasyTVC_LogRingInit(&ring, storage, 2U);
    for (uint32_t timestamp = 1U; timestamp <= 3U; ++timestamp) {
        const EasyTVCLogRecord record = {.timestamp_ms = timestamp};
        EasyTVC_LogRingAppend(&ring, &record);
    }
    EasyTVCLogRecord record;
    assert(ring.count == 2U && ring.overflowed);
    assert(EasyTVC_LogRingGet(&ring, 0U, &record) && record.timestamp_ms == 2U);
    assert(EasyTVC_LogRingGet(&ring, 1U, &record) && record.timestamp_ms == 3U);
}

static void test_pyro_compile_lock(void)
{
    EasyTVCPyroSequencer sequencer;
    const EasyTVCPyroConfig config = {.pulse_ms = 500U};
    EasyTVC_PyroSequencerInit(&sequencer);

    assert(!EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_APOGEE,
                                     EASYTVC_PYRO_EVENT_DROGUE,
                                     true));
    assert(!EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_DESCENT,
                                     EASYTVC_PYRO_EVENT_MAIN,
                                     true));

    const EasyTVCPyroCommand command =
        EasyTVC_PyroSequencerStep(&sequencer,
                                  &config,
                                  EASYTVC_FLIGHT_APOGEE,
                                  true,
                                  true,
                                  true,
                                  10U);
    assert(!command.request_drogue_output);
    assert(!command.request_main_output);
}

static int fake_read(EasyTVCBus *bus, uint8_t reg, uint8_t *data, size_t length)
{
    const uint8_t *table = (const uint8_t *)bus->context;
    if (length == 0U) {
        return 0;
    }
    data[0] = table[reg];
    return 0;
}

static int fake_write(EasyTVCBus *bus, uint8_t reg, const uint8_t *data, size_t length)
{
    (void)bus;
    (void)reg;
    (void)data;
    (void)length;
    return 0;
}

static void test_sensor_identity_fakes(void)
{
    uint8_t accel_regs[1] = {EASYTVC_BMI088_ACCEL_CHIP_ID};
    uint8_t gyro_regs[1] = {EASYTVC_BMI088_GYRO_CHIP_ID};
    uint8_t baro_regs[0xD1];
    memset(baro_regs, 0, sizeof(baro_regs));
    baro_regs[EASYTVC_BME280_CHIP_ID_REG] = EASYTVC_BME280_CHIP_ID;

    EasyTVCBus accel = {.context = accel_regs, .write = fake_write, .read = fake_read};
    EasyTVCBus gyro = {.context = gyro_regs, .write = fake_write, .read = fake_read};
    EasyTVCBus baro = {.context = baro_regs, .write = fake_write, .read = fake_read};

    EasyTVCBmi088 imu;
    EasyTVCBme280 bme;
    EasyTVC_Bmi088Init(&imu, &accel, &gyro);
    EasyTVC_Bme280Init(&bme, &baro);
    assert(EasyTVC_Bmi088Probe(&imu));
    assert(EasyTVC_Bme280Probe(&bme));

    accel_regs[0] = 0x00U;
    assert(!EasyTVC_Bmi088Probe(&imu));
}

static void test_text_line(void)
{
    char buffer[40];
    EasyTVCTextLine line = {buffer, 0, sizeof(buffer)};
    EasyTVC_LineStr(&line, "S");
    EasyTVC_LineField(&line, 0);
    EasyTVC_LineField(&line, -45);
    EasyTVC_LineField(&line, INT32_MIN);
    EasyTVC_LineStr(&line, " ");
    EasyTVC_LineHex8(&line, 0x1E);
    assert(strcmp(buffer, "S,0,-45,-2147483648 0x1E") == 0);
    char small[6];
    EasyTVCTextLine cut = {small, 0, sizeof(small)};
    EasyTVC_LineInt(&cut, 1234567);   /* does not fit: cut off, still terminated */
    assert(strcmp(small, "12345") == 0);
}

static void test_telemetry_and_app(void)
{
    EasyTVCApp app;
    EasyTVC_AppInit(&app, 0U);

    EasyTVCAppInput input = {
        .gyro_rad_s = {0.0f, 0.0f, 0.0f},
        .accel_m_s2 = {0.0f, 0.0f, 9.80665f},
        .baro_altitude_m = 0.0f,
        .sensors_healthy = true,
        .physical_arm_qualified = true,
        .software_arm_request = true,
        .accel_is_gravity_reference = true,
        .now_ms = 0U,
        .dt_s = 0.01f,
    };

    EasyTVCAppOutput output = EasyTVC_AppStep(&app, &input);
    assert(output.flight.state == EASYTVC_FLIGHT_ARMED);
    assert(output.pyro.request_drogue_output == false);
    assert(strchr(output.telemetry, ',') != 0);
    assert(strstr(output.telemetry, ",1,") != 0);
}

/* Review 2026-12-16: a knock on the pad, a replayed sample, one low sample mid-burn. */
static EasyTVCFlightMachine armed_machine(EasyTVCFlightConfig config)
{
    EasyTVCFlightMachine machine;
    EasyTVC_FlightInit(&machine, &config, 0U);
    EasyTVCFlightInput input = healthy_input(1U);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    return machine;
}

static void test_launch_rejects_side_knock(void)
{
    EasyTVCFlightMachine machine = armed_machine(test_config());
    /* 2.3 g in total but only 1 g along the nose: a sideways knock, never a launch */
    for (uint32_t t = 10U; t <= 300U; t += 5U) {
        EasyTVCFlightInput input = healthy_input(t);
        input.acceleration_magnitude_g = 2.3f;
        /* Also cover mixed impacts with a large axial component. */
        input.axial_acceleration_g = t < 150U ? 1.0f : 1.85f;
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    }
    /* thrust along the nose still launches */
    EasyTVCFlightState state = EASYTVC_FLIGHT_ARMED;
    for (uint32_t t = 305U; t <= 400U; t += 5U) {
        EasyTVCFlightInput input = healthy_input(t);
        input.acceleration_magnitude_g = 2.3f;
        input.axial_acceleration_g = 2.25f;
        state = EasyTVC_FlightStep(&machine, &input).state;
    }
    assert(state == EASYTVC_FLIGHT_BOOST);
}

static void test_repeated_sample_never_confirms_launch(void)
{
    EasyTVCFlightMachine machine = armed_machine(test_config());
    EasyTVCFlightInput input = healthy_input(10U);
    input.acceleration_magnitude_g = 2.5f;
    input.axial_acceleration_g = 2.5f;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);   /* candidate starts */
    for (uint32_t t = 15U; t <= 200U; t += 5U) {                                    /* then only replays */
        input.now_ms = t;
        input.sample_repeated = true;
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    }
    /* Fresh readings interleaved with failures must never accumulate elapsed time. */
    for (uint32_t t = 205U; t < 405U; t += 5U) {
        input.now_ms = t;
        input.sample_repeated = (t % 20U) != 5U;
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    }
    input.sample_repeated = false;
    for (uint32_t t = 405U; t < 455U; t += 5U) {
        input.now_ms = t;
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    }
    input.now_ms = 455U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
}

static void test_replay_cannot_advance_estimators(void)
{
    EasyTVCApp app;
    EasyTVC_AppInit(&app, 0);
    EasyTVCAppInput in = {.sensors_healthy = true, .dt_s = 0.005f,
        .gyro_rad_s = {0.1f, 0, 0}, .accel_m_s2 = {0, 0, 20.0f}, .now_ms = UINT32_MAX - 4U};
    EasyTVCAppOutput first = EasyTVC_AppStep(&app, &in);
    in.now_ms = 0U;
    in.sensor_age_ms = 5U;
    EasyTVCAppOutput replay = EasyTVC_AppStep(&app, &in);
    assert(replay.euler.roll_rad == first.euler.roll_rad);
    assert(replay.nav.vertical_speed_m_s == first.nav.vertical_speed_m_s);
    in.sensor_age_ms = 0U;
    EasyTVCAppOutput next = EasyTVC_AppStep(&app, &in);
    assert(next.euler.roll_rad > first.euler.roll_rad);  /* wrap is a fresh timestamp */
    in.now_ms = UINT32_MAX;
    assert(EasyTVC_AppStep(&app, &in).euler.roll_rad == next.euler.roll_rad);
    in.now_ms = 0U;
    assert(EasyTVC_AppStep(&app, &in).euler.roll_rad == next.euler.roll_rad);
}

static void test_burnout_needs_confirmation(void)
{
    EasyTVCFlightConfig config = test_config();
    config.burnout_confirm_ms = 100U;
    config.sensor_fault_ms = 100U;
    EasyTVCFlightMachine machine = armed_machine(config);
    EasyTVCFlightInput input = healthy_input(10U);
    input.acceleration_magnitude_g = 3.0f;
    input.axial_acceleration_g = 3.0f;
    (void)EasyTVC_FlightStep(&machine, &input);
    input.now_ms = 70U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    /* one low sample after the minimum boost time, then thrust again: still BOOST */
    input.now_ms = 400U; input.axial_acceleration_g = 0.1f;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 405U; input.axial_acceleration_g = 3.0f;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    /* A read failure breaks the low interval, just as a return to high does. */
    input.axial_acceleration_g = 0.1f;
    input.now_ms = 410U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 505U;
    input.sample_repeated = true;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.sample_repeated = false;
    EasyTVCFlightState state = EASYTVC_FLIGHT_BOOST;
    for (uint32_t t = 510U; t < 610U; t += 5U) {
        input.now_ms = t;
        state = EasyTVC_FlightStep(&machine, &input).state;
        assert(state == EASYTVC_FLIGHT_BOOST);
    }
    input.now_ms = 610U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_COAST);
}

static void test_fault_ends_when_landed(void)
{
    EasyTVCFlightConfig config = test_config();
    config.landed_max_altitude_m = 30.0f;
    EasyTVCFlightMachine machine = armed_machine(config);
    EasyTVCFlightInput input = healthy_input(10U);
    input.acceleration_magnitude_g = 3.0f;
    input.axial_acceleration_g = 3.0f;
    (void)EasyTVC_FlightStep(&machine, &input);
    input.now_ms = 70U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    input.now_ms = 80U; input.sensors_healthy = false;          /* config.sensor_fault_ms = 0: FAULT at once */
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_FAULT);
    /* data back, still flying: FAULT holds, TVC on */
    input.sensors_healthy = true; input.altitude_m = 200.0f; input.vertical_speed_m_s = -8.0f;
    input.now_ms = 1000U;
    EasyTVCFlightOutput out = EasyTVC_FlightStep(&machine, &input);
    assert(out.state == EASYTVC_FLIGHT_FAULT && out.tvc_enabled);
    /* Low flat pressure plus high acceleration is not a landing. Even near
     * 1 g cannot start the landing timer during the early fault window. */
    input.altitude_m = 2.0f; input.vertical_speed_m_s = 0.1f;
    for (uint32_t t = 1010U; t < 6600U; t += 10U) {
        input.now_ms = t;
        const bool moving = t < 2000U || (t >= 4000U && t < 4700U);
        input.acceleration_magnitude_g = input.axial_acceleration_g = moving ? 2.1f : 1.0f;
        input.rotation_rate_rad_s = t >= 4700U && t < 5400U ? 0.3f : 0.0f;
        input.baro_stale = t >= 5400U && t < 6100U;
        input.sample_repeated = t == 6090U;
        out = EasyTVC_FlightStep(&machine, &input);
        assert(out.state == EASYTVC_FLIGHT_FAULT && out.tvc_enabled);
        assert(!out.drogue_deploy_requested && !out.main_deploy_requested);
    }
    input.now_ms = 6600U;
    out = EasyTVC_FlightStep(&machine, &input);
    assert(out.state == EASYTVC_FLIGHT_LANDED && !out.tvc_enabled);
    assert(!machine.drogue_requested && !out.drogue_deploy_requested);
    assert(!EasyTVC_ChuteShouldOpen(true, 6530U, out.state, false, 8000U));
    assert(EasyTVC_ChuteShouldOpen(true, 8000U, out.state, false, 8000U));
}

static void test_controller_gap_before_arming(void)
{
    /* a 150 ms sensor gap on the pad must not delay the first correction after launch */
    EasyTVCController c;
    EasyTVC_ControllerReset(&c);
    EasyTVCSettings settings;
    EasyTVC_SettingsDefault(&settings);
    const EasyTVCQuaternion level = {1.0f, 0.0f, 0.0f, 0.0f};
    const float h = 0.5f * 3.0f * 0.01745329252f;   /* 3 degrees about body X */
    const EasyTVCQuaternion tilted = {cosf(h), sinf(h), 0.0f, 0.0f};
    (void)EasyTVC_ControllerStep(&c, &settings, &level, 0U, 0U, 0.005f, true, true, false);
    for (uint32_t t = 150U; t < 1000U; t += 5U) {          /* good samples again after the gap */
        (void)EasyTVC_ControllerStep(&c, &settings, &level, t, t, 0.005f, true, true, false);
    }
    const EasyTVCControlOutput out = EasyTVC_ControllerStep(&c, &settings, &tilted, 1000U, 1000U, 0.005f,
                                                            true, true, true);
    assert(out.enabled && !out.fault);
    assert(fabsf(out.command[0]) > 0.0f);   /* steering at once, not holding a centred command */
}

int main(void)
{
    test_landed_needs_low_altitude();
    test_launch_rejects_side_knock();
    test_repeated_sample_never_confirms_launch();
    test_replay_cannot_advance_estimators();
    test_burnout_needs_confirmation();
    test_fault_ends_when_landed();
    test_controller_gap_before_arming();
    test_flight_machine();
    test_fault_on_unhealthy_sensors();
    test_pid();
    test_attitude();
    test_logger();
    test_pyro_compile_lock();
    test_sensor_identity_fakes();
    test_text_line();
    test_telemetry_and_app();
    return 0;
}
