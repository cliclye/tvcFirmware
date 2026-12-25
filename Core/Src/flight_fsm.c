#include "flight_fsm.h"

#include <math.h>

static bool elapsed_at_least(uint32_t now_ms, uint32_t since_ms, uint32_t duration_ms)
{
    return (uint32_t)(now_ms - since_ms) >= duration_ms;
}

static float absolute_value(float value)
{
    return value < 0.0f ? -value : value;
}

static void transition(EasyTVCFlightMachine *machine,
                       EasyTVCFlightState next_state,
                       uint32_t now_ms)
{
    machine->state = next_state;
    machine->state_entered_ms = now_ms;
    machine->landed_candidate_active = false;
}

void EasyTVC_FlightInit(EasyTVCFlightMachine *machine,
                        const EasyTVCFlightConfig *config,
                        uint32_t now_ms)
{
    machine->config = *config;
    machine->state = EASYTVC_FLIGHT_IDLE;
    machine->state_entered_ms = now_ms;
    machine->launch_candidate_ms = now_ms;
    machine->launch_ms = now_ms;
    machine->landed_candidate_ms = now_ms;
    machine->launch_candidate_active = false;
    machine->landed_candidate_active = false;
    machine->launched = false;
    machine->burnout_candidate_active = false;
    machine->burnout_candidate_ms = now_ms;
    machine->drogue_requested = false;
    machine->main_requested = false;
    machine->unhealthy_active = false;
    machine->unhealthy_since_ms = now_ms;
}

/* Bad data for config.sensor_fault_ms in a row. */
static bool sensors_failed(EasyTVCFlightMachine *machine, const EasyTVCFlightInput *input, bool good)
{
    if (good) {
        machine->unhealthy_active = false;
        return false;
    }
    if (!machine->unhealthy_active) {
        machine->unhealthy_active = true;
        machine->unhealthy_since_ms = input->now_ms;
    }
    return (uint32_t)(input->now_ms - machine->unhealthy_since_ms) >= machine->config.sensor_fault_ms;
}

bool EasyTVC_FlightStill(float acceleration_magnitude_g, float rotation_rate_rad_s)
{
    return absolute_value(acceleration_magnitude_g - 1.0f) < 0.08f && rotation_rate_rad_s < 0.05f;
}

static bool still(const EasyTVCFlightInput *input)
{
    return EasyTVC_FlightStill(input->acceleration_magnitude_g, input->rotation_rate_rad_s);
}

/* `condition` has held for landed_confirm_ms in a row. */
static bool at_rest(EasyTVCFlightMachine *machine, const EasyTVCFlightInput *input, bool condition)
{
    if (condition) {
        if (!machine->landed_candidate_active) {
            machine->landed_candidate_active = true;
            machine->landed_candidate_ms = input->now_ms;
        } else {
            return elapsed_at_least(input->now_ms,
                                    machine->landed_candidate_ms,
                                    machine->config.landed_confirm_ms);
        }
    } else {
        machine->landed_candidate_active = false;
    }
    return false;
}

/* A flat pressure trace can drive the estimated speed toward zero in flight.
 * Require independent signs of rest for the entire confirmation interval. */
static void landed_check(EasyTVCFlightMachine *machine, const EasyTVCFlightInput *input)
{
    if (at_rest(machine, input, still(input) && !input->baro_stale &&
                absolute_value(input->vertical_speed_m_s) <= machine->config.landed_speed_m_s &&
                (machine->config.landed_max_altitude_m <= 0.0f ||
                 absolute_value(input->altitude_m) <= machine->config.landed_max_altitude_m))) {
        transition(machine, EASYTVC_FLIGHT_LANDED, input->now_ms);
    }
}

static void launch(EasyTVCFlightMachine *machine, uint32_t now_ms)
{
    machine->launch_ms = now_ms;
    machine->launched = true;
    machine->unhealthy_active = false;       /* the sensor grace time starts fresh in flight */
    transition(machine, EASYTVC_FLIGHT_BOOST, now_ms);
}

EasyTVCFlightOutput EasyTVC_FlightStep(EasyTVCFlightMachine *machine,
                                       const EasyTVCFlightInput *input)
{
    bool drogue_event = false;
    bool main_event = false;
    EasyTVCFlightOutput output = {
        .state = machine->state,
        .log_active = false,
        .tvc_enabled = false,
        .drogue_deploy_requested = false,
        .main_deploy_requested = false,
        .false_launch = false,
        .fault = false,
    };

    const bool finite = isfinite(input->acceleration_magnitude_g) && isfinite(input->axial_acceleration_g) &&
        isfinite(input->altitude_m) && isfinite(input->vertical_speed_m_s) && isfinite(input->rotation_rate_rad_s);
    const bool valid = input->sensors_healthy && finite;
    const bool fresh = valid && !input->sample_repeated;
    if (!fresh) {
        /* Leaving a timer running across a gap credits the missing time to
         * the next good sample, even when the replay itself was ignored. */
        machine->launch_candidate_active = false;
        machine->burnout_candidate_active = false;
        machine->landed_candidate_active = false;
    }
    if (machine->state != EASYTVC_FLIGHT_IDLE && machine->state != EASYTVC_FLIGHT_ARMED &&
        machine->state != EASYTVC_FLIGHT_LANDED && machine->state != EASYTVC_FLIGHT_FAULT &&
        (!finite || sensors_failed(machine, input, input->sensors_healthy && !input->sample_repeated))) {
        /* in flight: garbage numbers at once, unhealthy sensors only once it has lasted */
        transition(machine, EASYTVC_FLIGHT_FAULT, input->now_ms);
    }
    if (machine->state == EASYTVC_FLIGHT_BOOST && !input->physical_arm_qualified) {
        transition(machine, EASYTVC_FLIGHT_FAULT, input->now_ms);
    }

    if (machine->launched && input->on_ground &&
        elapsed_at_least(input->now_ms, machine->launch_ms, machine->config.ground_clock_ms)) {
        /* A knock or a grab was taken for a launch: no backup timer may run out on the ground. If it
         * does fly after all, the clock goes on from about the right time. */
        machine->launch_ms = input->now_ms - machine->config.ground_clock_ms;
    }

    switch (machine->state) {
    case EASYTVC_FLIGHT_IDLE:
        machine->launch_candidate_active = false;
        machine->unhealthy_active = false;
        if (fresh && input->physical_arm_qualified &&
            input->software_arm_request) {
            transition(machine, EASYTVC_FLIGHT_ARMED, input->now_ms);
        }
        break;

    case EASYTVC_FLIGHT_ARMED:
        /* Still on the pad: bad data disarms (the pad must re-qualify) rather than latching FAULT,
         * which could only be cleared by a power cycle. It takes the same grace time as in flight:
         * a bad sample can never count toward a launch, and one clipped reading at ignition must
         * not cancel the arm, or the rocket flies with no steering and no parachute. */
        if (!input->physical_arm_qualified || !input->software_arm_request ||
            sensors_failed(machine, input, valid)) {
            transition(machine, EASYTVC_FLIGHT_IDLE, input->now_ms);
            break;
        }
        if (fresh && machine->config.launch_speed_m_s > 0.0f &&
            input->gained_speed_m_s >= machine->config.launch_speed_m_s) {
            launch(machine, input->now_ms);
        } else if (fresh && input->acceleration_magnitude_g >= machine->config.launch_accel_g &&
            input->axial_acceleration_g >= input->acceleration_magnitude_g * 0.9f) {
            /* Thrust pushes along the rocket: nearly all of the acceleration must be axial, so a
             * sideways knock on the pad (high total, little along the nose) is not a launch. */
            if (!machine->launch_candidate_active) {
                machine->launch_candidate_active = true;
                machine->launch_candidate_ms = input->now_ms;
            } else if (elapsed_at_least(input->now_ms,
                                        machine->launch_candidate_ms,
                                        machine->config.launch_confirm_ms)) {
                launch(machine, input->now_ms);
            }
        } else {
            machine->launch_candidate_active = false;
        }
        break;

    case EASYTVC_FLIGHT_BOOST:
        if (!fresh) break;
        if (input->on_ground && at_rest(machine, input, still(input))) {
            output.false_launch = true;
            break;
        }
        if (elapsed_at_least(input->now_ms, machine->launch_ms, machine->config.minimum_boost_ms) &&
            input->axial_acceleration_g < machine->config.burnout_axial_accel_g) {
            if (!machine->burnout_candidate_active) {
                machine->burnout_candidate_active = true;
                machine->burnout_candidate_ms = input->now_ms;
            }
            if (elapsed_at_least(input->now_ms, machine->burnout_candidate_ms,
                                 machine->config.burnout_confirm_ms)) {
                machine->burnout_candidate_active = false;
                transition(machine, EASYTVC_FLIGHT_COAST, input->now_ms);
            }
        } else {
            machine->burnout_candidate_active = false;
        }
        break;

    case EASYTVC_FLIGHT_COAST:
        if (!fresh) break;
        if (input->on_ground) {
            /* tilted over after a false launch, the axial reading looks like burnout: there is no
             * apogee without a flight */
            output.false_launch = at_rest(machine, input, still(input));
            break;
        }
        if (elapsed_at_least(input->now_ms, machine->launch_ms, machine->config.failsafe_apogee_ms) ||
            (!input->baro_stale && input->vertical_speed_m_s <= 0.0f && !input->still_climbing &&
             elapsed_at_least(input->now_ms, machine->launch_ms, machine->config.minimum_apogee_ms))) {
            machine->drogue_requested = true;
            drogue_event = true;
            transition(machine, EASYTVC_FLIGHT_APOGEE, input->now_ms);
        }
        break;

    case EASYTVC_FLIGHT_APOGEE:
        transition(machine, EASYTVC_FLIGHT_DESCENT, input->now_ms);
        break;

    case EASYTVC_FLIGHT_DESCENT:
        if (!fresh || input->baro_stale) {
            machine->landed_candidate_active = false;
            break;                    /* grace time: no main / landed decisions on bad data */
        }
        if (!machine->main_requested &&
            input->vertical_speed_m_s < 0.0f &&
            input->altitude_m <= machine->config.main_deploy_altitude_m) {
            machine->main_requested = true;
            main_event = true;
        }

        landed_check(machine, input);
        break;

    case EASYTVC_FLIGHT_LANDED:
        break;

    case EASYTVC_FLIGHT_FAULT:
        /* A fault can skip COAST and APOGEE altogether. Until an actual apogee
         * event or the existing failsafe window has passed, even a plausible
         * rest reading is insufficient to start a landing confirmation. */
        if (fresh && machine->launched &&
            (machine->drogue_requested || elapsed_at_least(input->now_ms, machine->launch_ms,
                                                          machine->config.failsafe_apogee_ms))) {
            landed_check(machine, input);
        } else {
            machine->landed_candidate_active = false;
        }
        break;

    default:
        transition(machine, EASYTVC_FLIGHT_FAULT, input->now_ms);
        break;
    }

    if (output.false_launch) {
        /* back to waiting for the real one: still armed, so tipping it over or DISARM from the
         * ground works again, and a launch a moment later still gets its steering and parachute */
        machine->launched = false;
        machine->launch_candidate_active = false;
        transition(machine, EASYTVC_FLIGHT_ARMED, input->now_ms);
    }

    output.state = machine->state;
    output.log_active = machine->state != EASYTVC_FLIGHT_IDLE &&
                        machine->state != EASYTVC_FLIGHT_LANDED;
    /* TVC steers from launch (+ the enable delay) through boost, coast, apogee, descent and even
     * FAULT, and only stops once LANDED is confirmed: a finless rocket with a centred gimbal just
     * tumbles, so no state change in the air may switch it off. (Bad data is handled in the
     * controller: hold, then centre, then resume as soon as the data is good again.) */
    output.tvc_enabled = machine->launched && machine->state != EASYTVC_FLIGHT_LANDED &&
                         elapsed_at_least(input->now_ms,
                                          machine->launch_ms,
                                          machine->config.tvc_enable_delay_ms);
    output.drogue_deploy_requested = drogue_event;
    output.main_deploy_requested = main_event;
    output.fault = machine->state == EASYTVC_FLIGHT_FAULT;
    return output;
}
