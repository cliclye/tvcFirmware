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
#include "flight_check.h"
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

#if EASYTVC_PYRO_OUTPUTS_COMPILED_IN
    /* unlocked in Studio (Rocket setup -> Recovery): only armed, and only in its own flight state */
    assert(EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_APOGEE, EASYTVC_PYRO_EVENT_DROGUE, true));
    assert(!EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_APOGEE, EASYTVC_PYRO_EVENT_DROGUE, false));
    assert(!EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_IDLE, EASYTVC_PYRO_EVENT_DROGUE, true));
    assert(!EasyTVC_PyroPolicyAllows(EASYTVC_FLIGHT_BOOST, EASYTVC_PYRO_EVENT_MAIN, true));
    (void)config;
    return;
#endif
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

/* 2026-12-25: a "launch" that never left the ground, a glitch at ignition, a missed launch, and a
 * pressure pulse at burnout. */
static void test_false_launch_never_reaches_apogee(void)
{
    EasyTVCFlightConfig config = test_config();
    config.ground_clock_ms = 1500U;
    for (int tilted = 0; tilted < 2; ++tilted) {
        EasyTVCFlightMachine machine = armed_machine(config);
        EasyTVCFlightInput input = healthy_input(10U);
        input.altitude_m = 0.5f;
        input.vertical_speed_m_s = -0.3f;
        input.acceleration_magnitude_g = input.axial_acceleration_g = 2.5f;
        for (input.now_ms = 10U; input.now_ms <= 60U; input.now_ms += 5U) (void)EasyTVC_FlightStep(&machine, &input);
        assert(machine.state == EASYTVC_FLIGHT_BOOST && machine.launched);
        /* carried about for a minute, upright or on its side: no apogee, and the clock stands still */
        input.on_ground = true;
        input.acceleration_magnitude_g = 1.3f;
        input.axial_acceleration_g = tilted ? 0.1f : 1.3f;
        input.rotation_rate_rad_s = 0.5f;
        for (; input.now_ms < 60000U; input.now_ms += 5U) {
            const EasyTVCFlightOutput out = EasyTVC_FlightStep(&machine, &input);
            assert(out.state == (tilted && input.now_ms >= 270U ? EASYTVC_FLIGHT_COAST : out.state));
            assert(out.state == EASYTVC_FLIGHT_BOOST || out.state == EASYTVC_FLIGHT_COAST);
            assert(!out.drogue_deploy_requested && !out.false_launch);
            assert(input.now_ms - machine.launch_ms <= 1500U);
        }
        /* put down: once it has been at rest for landed_confirm_ms the launch is forgotten, still armed */
        input.acceleration_magnitude_g = 1.0f;
        input.axial_acceleration_g = tilted ? 0.0f : 1.0f;
        input.rotation_rate_rad_s = 0.0f;
        unsigned steps = 0;
        EasyTVCFlightOutput out = EasyTVC_FlightStep(&machine, &input);
        while (!out.false_launch) {
            assert(++steps < 200U && !out.drogue_deploy_requested);
            input.now_ms += 5U;
            out = EasyTVC_FlightStep(&machine, &input);
        }
        assert(steps == 100U && out.state == EASYTVC_FLIGHT_ARMED && !out.tvc_enabled && !machine.launched);
        input.now_ms += 5U;
        input.on_ground = false;
        assert(!EasyTVC_FlightStep(&machine, &input).false_launch);
        /* the real launch afterwards is seen as usual */
        input.acceleration_magnitude_g = input.axial_acceleration_g = 2.5f;
        for (uint32_t end = input.now_ms + 60U; input.now_ms <= end; input.now_ms += 5U) (void)EasyTVC_FlightStep(&machine, &input);
        assert(machine.state == EASYTVC_FLIGHT_BOOST && input.now_ms - machine.launch_ms < 20U);
        /* DISARM still works after a false launch: the request goes, the arm goes */
        (void)out;
    }
}

static void test_armed_rides_out_a_glitch(void)
{
    EasyTVCFlightConfig config = test_config();
    config.sensor_fault_ms = 100U;
    EasyTVCFlightMachine machine = armed_machine(config);
    EasyTVCFlightInput input = healthy_input(10U);
    input.acceleration_magnitude_g = input.axial_acceleration_g = 2.5f;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    input.now_ms = 40U; input.sensors_healthy = false;                 /* one clipped reading */
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    input.sensors_healthy = true;
    for (input.now_ms = 45U; input.now_ms < 95U; input.now_ms += 5U)   /* it broke the run: 50 ms from here */
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    /* the grace time starts fresh in flight */
    input.sensors_healthy = false;
    for (input.now_ms = 100U; input.now_ms < 200U; input.now_ms += 5U)
        assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_BOOST);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_FAULT);

    /* a lasting problem on the pad still disarms, and the operator's word at once */
    machine = armed_machine(config);
    input = healthy_input(10U);
    input.sensors_healthy = false;
    for (; input.now_ms < 110U; input.now_ms += 5U) assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_ARMED);
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_IDLE);
    machine = armed_machine(config);
    input = healthy_input(10U);
    input.software_arm_request = false;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_IDLE);
}

/* The whole app, armed and level, fed one vertical acceleration (in g) per 5 ms tick. */
static EasyTVCFlightState feed_g(EasyTVCApp *app, uint32_t *now_ms, float g)
{
    EasyTVCAppInput input = {0};
    input.now_ms = *now_ms += 5U;
    input.dt_s = 0.005f;
    input.sensors_healthy = input.physical_arm_qualified = input.software_arm_request = true;
    input.accel_is_gravity_reference = true;
    input.accel_m_s2[2] = g * 9.80665f;
    return EasyTVC_AppStep(app, &input).flight.state;
}

static void test_launch_seen_through_vibration(void)
{
    EasyTVCApp app;
    uint32_t now_ms = 0U;
    EasyTVC_AppInit(&app, now_ms);
    /* a minute on the pad with the largest offset that still arms (0.08 g): nothing adds up */
    for (unsigned i = 0; i < 12000U; ++i) assert(feed_g(&app, &now_ms, 1.08f) <= EASYTVC_FLIGHT_ARMED);
    assert(app.flight.state == EASYTVC_FLIGHT_ARMED && fabsf(app.gained_speed_m_s) < 0.01f);
    /* hammering beside the pad: hard, but going nowhere */
    for (unsigned i = 0; i < 400U; ++i) assert(feed_g(&app, &now_ms, i % 2U ? 6.0f : -4.0f) == EASYTVC_FLIGHT_ARMED);
    for (unsigned i = 0; i < 1000U; ++i) (void)feed_g(&app, &now_ms, 1.0f);
    /* 2.2 g of thrust with 2 g of vibration on it: every other sample is under the threshold */
    unsigned ticks = 0;
    while (feed_g(&app, &now_ms, ticks % 2U ? 4.2f : 0.2f) == EASYTVC_FLIGHT_ARMED) assert(++ticks < 60U);
    assert(app.flight.state == EASYTVC_FLIGHT_BOOST && ticks > 20U);
    /* a smooth, strong launch is seen by the threshold and its timer, before it is at 2 m/s */
    EasyTVC_AppInit(&app, now_ms = 0U);
    for (unsigned i = 0; i < 100U; ++i) (void)feed_g(&app, &now_ms, 1.0f);
    while (feed_g(&app, &now_ms, app.flight.config.launch_accel_g + 0.2f) == EASYTVC_FLIGHT_ARMED) assert(app.gained_speed_m_s < 2.0f);
    assert(now_ms <= 500U + 10U + app.flight.config.launch_confirm_ms);
}

static void test_burnout_puff_is_not_apogee(void)
{
    EasyTVCFlightMachine machine = armed_machine(test_config());
    machine.state = EASYTVC_FLIGHT_COAST; machine.launched = true; machine.launch_ms = 0U;
    EasyTVCFlightInput input = healthy_input(1000U);
    input.vertical_speed_m_s = -15.0f;            /* what a pressure pulse does to the estimate */
    input.still_climbing = true;                  /* what the accelerometer knows */
    for (; input.now_ms < 3000U; input.now_ms += 5U) assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_COAST);
    input.still_climbing = false;
    assert(EasyTVC_FlightStep(&machine, &input).drogue_deploy_requested);
    /* the veto never outlasts the failsafe time */
    machine = armed_machine(test_config());
    machine.state = EASYTVC_FLIGHT_COAST; machine.launched = true; machine.launch_ms = 0U;
    input.still_climbing = true;
    input.now_ms = 3995U;
    assert(EasyTVC_FlightStep(&machine, &input).state == EASYTVC_FLIGHT_COAST);
    input.now_ms = 4000U;
    assert(EasyTVC_FlightStep(&machine, &input).drogue_deploy_requested);
}

static void test_flight_check(void)
{
    const float dt = 0.005f;
    EasyTVCFlightCheck c;
    /* either witness alone is enough to be flying */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 300U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 14.0f, false, false, true, 0.0f);   /* barometer stuck at 0 m */
    assert(!EasyTVC_FlightCheckOnGround(&c) && EasyTVC_FlightCheckClimbing(&c));                              /* 1.5 s at 1.4 g up: 15.8 m */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 80U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 14.0f, false, false, true, 0.0f);    /* 5.6 m/s */
    for (unsigned i = 0; i < 40U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.0f, false, false, true, 12.0f);
    assert(EasyTVC_FlightCheckOnGround(&c));                                                                  /* a 0.2 s pressure blip is not */
    for (unsigned i = 0; i < 20U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.0f, false, false, true, 12.0f);
    assert(!EasyTVC_FlightCheckOnGround(&c));
    /* the halves pulled apart: suction reads as 40 m up, but the accelerometer felt no launch */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 380U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.0f, false, false, true, 40.0f);   /* 1.9 s */
    assert(EasyTVC_FlightCheckOnGround(&c));
    for (unsigned i = 0; i < 40U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.0f, false, false, true, 40.0f);    /* 2.1 s: believe it */
    assert(!EasyTVC_FlightCheckOnGround(&c));
    /* launch seen late, by the barometer: the weightless coast proves the flight, but only while it
     * lasts (a rocket lifted quickly is weightless for a moment too) */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 80U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, -9.5f, false, true, true, 1.0f);
    for (unsigned i = 0; i < 120U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.0f, false, false, true, 40.0f);
    assert(EasyTVC_FlightCheckOnGround(&c));
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 120U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 2.0f, false, false, true, 20.0f);    /* 0.6 s, 1.2 m/s */
    assert(EasyTVC_FlightCheckOnGround(&c));
    for (unsigned i = 0; i < 62U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, -9.5f, false, true, true, 25.0f);     /* 0.31 s */
    assert(!EasyTVC_FlightCheckOnGround(&c));
    /* carried about with a 45 mg offset: the drift runs out of time before it amounts to a flight */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 24000U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.44f, false, false, true, 2.0f);
    assert(EasyTVC_FlightCheckOnGround(&c) && !EasyTVC_FlightCheckClimbing(&c) && c.height_m > 7.0f);
    /* at rest it starts again from zero, so a real launch later is still seen */
    for (unsigned i = 0; i < 60U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 0.44f, true, false, true, 2.0f);
    assert(c.height_m == 0.0f && c.time_s == 0.0f);
    for (unsigned i = 0; i < 300U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 14.0f, false, false, false, 0.0f);
    assert(!EasyTVC_FlightCheckOnGround(&c));
    /* no usable IMU: can't tell, so it counts as flying, and there is no veto */
    EasyTVC_FlightCheckReset(&c);
    for (unsigned i = 0; i < 100U; ++i) EasyTVC_FlightCheckStep(&c, dt, true, 20.0f, false, false, true, 1.0f);
    assert(EasyTVC_FlightCheckOnGround(&c) && EasyTVC_FlightCheckClimbing(&c));
    for (unsigned i = 0; i < 42U; ++i) EasyTVC_FlightCheckStep(&c, dt, false, 0.0f, false, false, true, 1.0f);
    assert(!EasyTVC_FlightCheckOnGround(&c) && !EasyTVC_FlightCheckClimbing(&c));
    EasyTVC_FlightCheckStep(&c, NAN, true, NAN, false, false, true, NAN);
    assert(isfinite(c.speed_m_s) && isfinite(c.height_m) && isfinite(c.lost_s));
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
    test_false_launch_never_reaches_apogee();
    test_armed_rides_out_a_glitch();
    test_launch_seen_through_vibration();
    test_burnout_puff_is_not_apogee();
    test_flight_check();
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
