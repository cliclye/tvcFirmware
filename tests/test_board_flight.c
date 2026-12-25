/* The real board program (main.c) flown on a simulated F15 rocket, with the pyro outputs compiled in.
 * Nothing here is hardware: the parachute output is a stub that records when it was switched on.
 *
 *   easytvc_test_board_flight                      every scenario, each with a few seeds
 *   easytvc_test_board_flight <scenario> [seed]    one of them
 *
 * One scenario per process (the firmware starts from clean static storage): normal flights, the ways a flight goes wrong, and the ways an armed rocket
 * gets handled on the ground. With a seed, the rocket, the motor, the sensor errors and the event
 * itself are varied at random. The two rules checked throughout:
 *   - a rocket that flew gets its parachute charge, once, near apogee;
 *   - a rocket that never left the ground never fires it. */
#define EASYTVC_PYRO_OUTPUTS_COMPILED_IN 1
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#define main board_main
#include "../Core/Src/main.c"
#undef main

#define PI 3.14159265358979
#define G_REAL 9.80665

static const char *scenario;
static bool is_case(const char *name) { return strcmp(scenario, name) == 0; }

/* ---- fake clock: 100 us per poll ---- */
static uint32_t clock_us;
bool STM32_SystemInit(void) { return true; }
bool STM32_ResetWasAbnormal(void) { return is_case("reset"); }
void STM32_DelayMilliseconds(uint32_t ms) { clock_us += ms * 1000U; }
uint32_t STM32_Micros(void) { clock_us += 100U; return clock_us; }
uint32_t STM32_Millis(void) { return clock_us / 1000U; }
void STM32_WatchdogStart(void) {}
void STM32_WatchdogFeed(void) { if (clock_us > 120000000U) abort(); }

/* ---- the scenario's numbers (a seed varies them) ---- */
static uint32_t rng = 12345;
static double uniform(double lo, double hi)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return lo + (hi - lo) * ((double)(rng >> 8) / 16777216.0);
}
static double noise(void)      /* about unit RMS */
{
    double sum = 0;
    for (int i = 0; i < 4; ++i) sum += uniform(-0.5, 0.5);
    return sum * 1.73;
}
static struct {
    double mass, thrust, tumble;             /* kg, scale, rad/s after burnout */
    double accel_bias[3], gyro_bias[3];      /* g, rad/s: body frame */
    double vibration;                        /* g RMS on the accelerometer while the motor burns */
    double baro_noise;                       /* Pa RMS */
    double puff_pa, puff_at, puff_s;         /* pressure pulse in the electronics bay, from burnout */
    double yank_g, yank_s;                   /* the false launch */
    double lift, lean;                       /* then picked up by this much (m) and tipped this far (rad) */
    double put_down;                         /* s after the grab: laid down where it is, at rest */
    double suck_pa, suck_at, suck_s;         /* suction in the electronics bay as the halves are pulled apart */
    double second_event;                     /* s after the first: real ignition, or another knock */
} P = {.mass = 0.9433, .thrust = 1.0, .accel_bias = {0.02, -0.02, 0.02}, .gyro_bias = {0.009, -0.006, 0.003},
       .vibration = 0.3, .baro_noise = 1.5, .yank_g = 2.3, .yank_s = 0.060, .put_down = 1e9, .second_event = 1e9};

/* ---- the rocket: vertical motion on the measured F15 curve, and rotation about body X ---- */
static const double F15[][2] = {
    {0, 0}, {0.063, 2.127}, {0.118, 4.407}, {0.158, 8.359}, {0.228, 13.68}, {0.340, 20.82}, {0.386, 26.75}, {0.425, 25.38},
    {0.481, 22.19}, {0.583, 17.93}, {0.883, 16.11}, {1.191, 14.59}, {1.364, 15.35}, {1.569, 15.65}, {1.727, 14.74},
    {2.00, 14.28}, {2.39, 13.68}, {2.68, 13.08}, {2.96, 13.07}, {3.25, 13.05}, {3.35, 13.0}, {3.39, 7.30}, {3.40, 0.0}};
#define BURN_S 3.40

static double sim_t, armed_t = -1, event_t = -1;   /* event_t: ignition, or the false launch */
static double ignition_t = 1e9;
static double h, v, theta, omega, alpha, impulse, peak_h, peak_t;
static double acc_w[2] = {0, G_REAL};              /* specific force at the CG: world horizontal, vertical */
static bool flying, down_again;

static double thrust_at(double t)
{
    if (t <= 0 || t >= BURN_S) return 0;
    unsigned i = 1;
    while (F15[i][0] < t) ++i;
    const double u = (t - F15[i - 1][0]) / (F15[i][0] - F15[i - 1][0]);
    return P.thrust * (F15[i - 1][1] + u * (F15[i][1] - F15[i - 1][1]));
}

/* yanked up for yank_s, then stopped: launch detection sees a launch */
static void yank(double t)
{
    if (t >= 0 && t < P.yank_s) acc_w[1] = P.yank_g * G_REAL;
    else if (t >= P.yank_s && t < P.yank_s + 0.150) acc_w[1] = G_REAL * (1.0 - (P.yank_g - 1.0) * P.yank_s / 0.150);
}

static void turn(double rate, double dt) { alpha = (rate - omega) / dt; omega = rate; theta += omega * dt; }

static bool on_the_ground_case(void)
{
    return is_case("knock") || is_case("two_knocks") || is_case("grab") || is_case("grab_put_down") ||
           is_case("quiet_pad") || is_case("gust") || is_case("disarm") || is_case("pull_apart");
}

static void rocket_step(double dt)
{
    sim_t += dt;
    acc_w[0] = 0; acc_w[1] = G_REAL; alpha = 0;
    const double t = event_t < 0 ? -1 : sim_t - event_t;
    if (t < 0) return;
    const bool knocked = is_case("knock") || is_case("two_knocks") || is_case("knock_then_fly") || is_case("grab") ||
                         is_case("grab_put_down") || is_case("pull_apart");
    if (knocked) yank(t);
    if (is_case("two_knocks")) yank(t - P.second_event);
    if (is_case("gust")) { acc_w[0] = 0.10 * G_REAL * sin(2 * PI * 3.0 * t); return; }
    if (is_case("pull_apart")) {
        /* a dud on the pad, still armed: someone holds it and pulls the top half off */
        const double pull = t - P.yank_s - 0.150;
        if (pull > 0 && t < P.suck_at + P.suck_s + 1.0) {
            acc_w[1] = G_REAL * (1.0 + 0.35 * sin(2 * PI * 4.0 * pull));
            turn(0.3 * sin(2 * PI * 1.5 * pull), dt);
        } else turn(0, dt);
        return;
    }
    if (is_case("grab") || is_case("grab_put_down")) {
        /* picked up, tipped over and carried about (with a seed: and pulled apart), never at rest
         * until it is put down */
        const double start = 0.3, lift_s = 1.0;
        if (t >= P.put_down) { turn(0, dt); acc_w[0] = 0; acc_w[1] = G_REAL; return; }
        if (t > start && t < start + lift_s) {
            const double u = (t - start) / lift_s;
            h = 0.5 * P.lift * (1 - cos(PI * u));
            acc_w[1] = G_REAL + 0.5 * P.lift * PI * PI * cos(PI * u);
            turn(P.lean / lift_s, dt);
        } else if (t >= start + lift_s) {
            const double s = t - start - lift_s, w1 = 2 * PI * 0.7, w2 = 2 * PI * 0.9;
            h = P.lift + 0.1 * sin(w1 * s);
            acc_w[1] = G_REAL - 0.1 * w1 * w1 * sin(w1 * s);
            acc_w[0] = -0.1 * w2 * w2 * sin(w2 * s);
            turn(0.4 * sin(2 * PI * 0.5 * s), dt);
        }
        return;
    }
    if (on_the_ground_case()) return;

    const double tb = sim_t - ignition_t;                     /* since ignition */
    if (tb < 0) return;
    if (down_again) { turn(0, dt); return; }
    const double thrust = thrust_at(tb);
    impulse += thrust * dt;
    const double m = P.mass - 0.060 * fmin(1.0, impulse / (49.18 * P.thrust));
    const double drag = 0.5 * 1.225 * 0.55 * 0.00456 * v * fabs(v);
    const double fy = -sin(theta) * thrust / m, fz = (cos(theta) * thrust - drag) / m;
    if (!flying) {
        if (fz <= G_REAL) return;                              /* still sitting on the pad */
        flying = true;
        h = v = 0;
    }
    acc_w[0] = fy; acc_w[1] = fz;
    v += (fz - G_REAL) * dt;
    h += v * dt;
    if (h > peak_h) { peak_h = h; peak_t = tb; }
    /* a finless rocket starts to tumble once the motor is out */
    turn(tb > BURN_S ? P.tumble * fmin(1.0, (tb - BURN_S) / 0.4) : 0, dt);
    if (h <= 0 && v < 0) { h = 0; v = 0; down_again = true; omega = 0; }
}

static void rocket_to_now(void) { while (sim_t + 0.0005 < clock_us * 1e-6) rocket_step(0.001); }
static double since_event(void) { return event_t < 0 ? -1 : sim_t - event_t; }
static double since_ignition(void) { return sim_t - ignition_t; }

/* ---- sensors ---- */
void EasyTVC_Bmi088Init(EasyTVCBmi088 *d, EasyTVCBus *a, EasyTVCBus *g) { (void)d; (void)a; (void)g; }
bool EasyTVC_Bmi088Probe(EasyTVCBmi088 *d) { (void)d; return true; }
bool EasyTVC_Bmi088Configure(EasyTVCBmi088 *d) { d->accel_ok = d->gyro_ok = true; return true; }
bool EasyTVC_Bmi088Read(EasyTVCBmi088 *d)
{
    rocket_to_now();
    const double t = since_ignition();
    d->accel_saturated = d->gyro_saturated = false;
    if (is_case("clip") && t > 0.300 && t < 0.306) d->accel_saturated = true;             /* one clipped reading at ignition */
    if (is_case("dropout") && t > 0.300 && t < 0.340) return false;                         /* 8 failed reads at ignition */
    if (is_case("missed_launch") && t > 0 && t < 1.2 && (unsigned)(t * 200.0) % 6U == 0U) d->accel_saturated = true;
    if (is_case("dead_imu") && t > 1.0) return false;
    const double burning = thrust_at(t) > 0 ? 1 : 0;
    const double rz = -0.19;                                                                /* the board sits aft of the CG */
    const double b_true[3] = {0, cos(theta) * acc_w[0] + sin(theta) * acc_w[1] - alpha * rz,
                              -sin(theta) * acc_w[0] + cos(theta) * acc_w[1] - omega * omega * rz};
    const double w_true[3] = {omega, 0, 0};
    double b[3], w[3];
    for (int i = 0; i < 3; ++i) {
        b[i] = b_true[i] + G_REAL * (P.accel_bias[i] + (0.004 + P.vibration * burning) * noise());
        w[i] = w_true[i] + P.gyro_bias[i] + (0.0026 + 0.03 * burning) * noise();
    }
    /* body -> sensor for EASYTVC_AXIS_POS_Y: b0 = s2, b1 = s0, b2 = s1 */
    d->accel_m_s2[2] = (float)b[0]; d->accel_m_s2[0] = (float)b[1]; d->accel_m_s2[1] = (float)b[2];
    d->gyro_rad_s[2] = (float)w[0]; d->gyro_rad_s[0] = (float)w[1]; d->gyro_rad_s[1] = (float)w[2];
    d->accel_x = d->accel_y = d->accel_z = 1;
    return true;
}
void EasyTVC_Bme280Init(EasyTVCBme280 *d, EasyTVCBus *b) { (void)d; (void)b; }
bool EasyTVC_Bme280Probe(EasyTVCBme280 *d) { (void)d; return true; }
bool EasyTVC_Bme280Configure(EasyTVCBme280 *d) { (void)d; return true; }
bool EasyTVC_Bme280Read(EasyTVCBme280 *d)
{
    rocket_to_now();
    const double t = since_ignition();
    if (is_case("dead_baro") && t > 1.0) return false;
    if (is_case("frozen_baro") && t > 1.0) return true;                                     /* the last value, for ever */
    double pa = 101325.0 * pow(1.0 - h / 44330.0, 5.2549) + P.baro_noise * noise();
    if (t > BURN_S + P.puff_at && t < BURN_S + P.puff_at + P.puff_s) pa += P.puff_pa;       /* the F15-0 vents forward */
    if (is_case("gust") && since_event() > 1.0 && since_event() < 3.0) pa -= 95.0;          /* 12 m/s across the static ports */
    const double pulled = since_event() - P.suck_at;
    if (P.suck_s > 0 && pulled > 0 && pulled < P.suck_s) pa -= P.suck_pa * fmin(1.0, 5.0 * pulled / P.suck_s);
    d->pressure = (uint32_t)lround(pa);
    d->temperature = 1500;
    return true;
}

/* ---- outputs and events ---- */
static int fires;
static bool p1_on;
static double fire_t = -1, fire_h, fire_v, on_ms;
static char events[4096];
void EasyTVC_GPIO_PyroWrite(uint8_t n, bool on)
{
    if (n != 1U) { assert(!on); return; }
    if (on && !p1_on && ++fires == 1) { fire_t = since_ignition(); fire_h = h; fire_v = v; }
    if (on) on_ms += 5.0;
    p1_on = on;
}
bool EasyTVC_USART2_QueueAll(const uint8_t *p, size_t n)
{
    char line[300], name[48] = "|";
    if (n >= sizeof(line)) return true;
    memcpy(line, p, n); line[n] = 0;
    const char *e = strstr(line, " EVT "), *comma = e ? strchr(e, ',') : NULL, *end = comma ? strchr(comma, ' ') : NULL;
    if (!end || (size_t)(end - comma) > sizeof(name) - 3U) return true;
    memcpy(name + 1, comma + 1, (size_t)(end - comma) - 1U);
    strcat(name, "|");
    if (!strstr(events, name) && strlen(events) + strlen(name) + 1U < sizeof(events)) strcat(events, name);
    return true;
}
static bool saw(const char *name) { char s[60]; snprintf(s, sizeof(s), "|%s|", name); return strstr(events, s) != NULL; }

void EasyTVC_GPIO_Init(void) {}
void EasyTVC_GPIO_HaltClockFault(void) { abort(); }
void EasyTVC_GPIO_LedSet(uint8_t led, bool on) { (void)led; (void)on; }
uint8_t EasyTVC_GPIO_ContinuityBits(void) { return 0; }
void EasyTVC_SPI1_Init(void) {}
void EasyTVC_SPI2_Init(void) {}
void EasyTVC_SPI3_Init(void) {}
void EasyTVC_I2C1_Init(void) {}
void EasyTVC_I2C2_Init(void) {}
void EasyTVC_HardwareBus_Init(void) {}
EasyTVCBus *EasyTVC_GetBMI088_AccelBus(void) { return NULL; }
EasyTVCBus *EasyTVC_GetBMI088_GyroBus(void) { return NULL; }
EasyTVCBus *EasyTVC_GetBME280Bus(void) { return NULL; }
void EasyTVC_ADC_Init(void) {}
uint16_t EasyTVC_ADC_Read(uint32_t c) { (void)c; return 0; }
uint16_t EasyTVC_ADC_VddaMv(uint16_t x) { (void)x; return 3300; }
void EasyTVC_USART2_Init(void) {}
void EasyTVC_UART4_Init(void) {}
int EasyTVC_USART2_Receive(uint8_t *p, size_t n) { (void)p; (void)n; return 0; }
size_t EasyTVC_USART2_QueueFree(void) { return 0; }
void EasyTVC_PWM_Init(void) {}
static uint16_t servo[5];
void EasyTVC_PWM_SetChannel(uint8_t channel, uint16_t pulse) { servo[channel] = pulse; }

/* ---- SD card: a valid stored calibration (the centres are a test fixture only) ---- */
static uint8_t sectors[2][DATA_LOGGER_SECTOR_SIZE];
static EasyTVCSettings effective;
bool DataLogger_Init(DataLogger *l, const char *header)
{
    (void)header;
    l->initialized = true;
    l->end_sector = DATA_LOGGER_SESSION_SECTORS;
    EasyTVCTunables stored = compiled_tunables();
    const uint32_t base = EasyTVC_TunablesCrc(&stored);
    if (stored.center_us[0] == 1500 && stored.center_us[1] == 1500) { stored.center_us[0] = 1305; stored.center_us[1] = 1365; }
    effective = settings_from(&stored);
    EasyTVC_TunablesEncode(&stored, base, 1, sectors[1]);
    return true;
}
bool DataLogger_ReadReserved(DataLogger *l, uint32_t s, uint8_t *data)
{
    (void)l;
    if (s - EASYTVC_TUNABLES_SECTOR > 1U) return false;
    memcpy(data, sectors[s - EASYTVC_TUNABLES_SECTOR], DATA_LOGGER_SECTOR_SIZE);
    return true;
}
bool DataLogger_WriteReserved(DataLogger *l, uint32_t s, const uint8_t *data)
{
    (void)l;
    if (s - EASYTVC_TUNABLES_SECTOR > 1U) return false;
    memcpy(sectors[s - EASYTVC_TUNABLES_SECTOR], data, DATA_LOGGER_SECTOR_SIZE);
    return true;
}
bool DataLogger_ReadSector(DataLogger *l, uint32_t s, uint8_t *data) { (void)l; (void)s; (void)data; return false; }
bool DataLogger_Flush(DataLogger *l) { (void)l; return true; }
void DataLogger_Poll(DataLogger *l) { (void)l; }
bool DataLogger_Log(DataLogger *l, const TelemetryRecord *r) { (void)l; (void)r; return true; }

/* ---- the end of every loop ---- */
static double detected_t = -1; /* launch detection, after ignition */
static double worst_swing;     /* both TVC axes together, 1 = full travel of one */
static void finish(void);
void EasyTVC_GPIO_BuzzerSet(bool on)
{
    (void)on;
    if (!tick) return;
    char reply[EASYTVC_LINK_MAX_PAYLOAD + 1U] = {0};
    if (tick == 20U) {
        const bool ok = link_handle(NULL, "ARM", "-", reply, sizeof(reply));
        if (is_case("reset")) {
            assert(!ok && fires == 0);
            printf("%-14s arming refused: %s\n", scenario, reply);
            exit(0);
        }
        assert(ok);
    }
    if (armed_t < 0 && app.flight.state == EASYTVC_FLIGHT_ARMED) {
        armed_t = sim_t;
        event_t = sim_t + (is_case("quiet_pad") ? 60.0 : 1.5);
        if (!on_the_ground_case()) ignition_t = event_t + (is_case("knock_then_fly") ? P.second_event : 0);
    }
    if (is_case("card_error")) logger.write_errors = since_ignition() > 0.30 ? 1U : 0U;
    if (is_case("disarm") && event_t > 0 && since_event() > -0.5 && pad.armed)
        assert(link_handle(NULL, "DISARM", "-", reply, sizeof(reply)));
    if (detected_t < 0 && app.flight.state == EASYTVC_FLIGHT_BOOST) detected_t = since_ignition();
    double sum = 0;
    for (unsigned i = 0; i < 2U; ++i) {
        const uint16_t pulse = servo[i ? EASYTVC_SERVO_B_CHANNEL : EASYTVC_SERVO_A_CHANNEL];
        const double x = pulse ? (pulse - effective.servo[i].center_us) / (double)(effective.servo[i].maximum_us - effective.servo[i].center_us) : 0;
        sum += x * x;
    }
    worst_swing = fmax(worst_swing, sqrt(sum));
    if (is_case("quiet_pad") ? since_event() > 0 : since_event() > 25.0) finish();
    if (clock_us > 110000000U) finish();
}

static void finish(void)
{
    const char *state = state_event(app.flight.state);
    printf("%-14s peak %5.1f m at T+%4.2f | fired %d", scenario, peak_h, peak_t, fires);
    if (fires) printf(" at T+%5.2f s, %5.1f m, %+5.1f m/s, %4.0f ms", fire_t, fire_h, fire_v, on_ms);
    if (!on_the_ground_case()) printf(" | seen T+%4.2f", detected_t);
    printf(" | ends %s | swing %.2f | %s\n", state, worst_swing, events);
    fflush(stdout);
    if (getenv("REPORT_ONLY")) exit(0);
    assert(worst_swing < 1.02);                                   /* never further diagonally than along one axis */
    if (on_the_ground_case()) {
        assert(fires == 0);
        if (is_case("quiet_pad") || is_case("gust")) assert(!saw("LAUNCH_DETECTED") && app.flight.state == EASYTVC_FLIGHT_ARMED);
        if (is_case("disarm")) assert(app.flight.state == EASYTVC_FLIGHT_IDLE && !pad.armed);
        if (is_case("knock") || is_case("two_knocks")) assert(saw("FALSE_LAUNCH") && app.flight.state == EASYTVC_FLIGHT_ARMED);
        if (is_case("pull_apart")) assert(!app.flight.launched && (!saw("LAUNCH_DETECTED") || saw("FALSE_LAUNCH")));
        if (is_case("grab_put_down") && saw("LAUNCH_DETECTED")) {
            assert(saw("FALSE_LAUNCH") && !app.flight.launched);
            if (P.lean > 0.5) assert(app.flight.state == EASYTVC_FLIGHT_IDLE && !pad.armed);   /* lying down: disarmed */
        }
        exit(0);
    }
    assert(peak_h > 12.0 && saw("LAUNCH_DETECTED"));
    /* steering has to start before the rocket has left the rail */
    if (!is_case("knock_then_fly")) assert(detected_t > 0.2 && detected_t < (P.mass > 1.0 ? 1.1 : 0.8));
    assert(fires == 1 && on_ms >= 990 && on_ms <= 1010);          /* once, for fire_ms */
    const bool timer_only = is_case("dead_baro") || is_case("dead_imu");
    assert(fire_t > peak_t - (is_case("knock_then_fly") ? 1.6 : 1.0));
    assert(fire_t < peak_t + (timer_only ? 1.6 : 0.6) || P.mass > 1.0);
    assert(fire_h > 5.0);
    exit(0);
}

static const char *const all[] = {
    "nominal", "heavy", "vibration", "tumble", "burnout_puff", "frozen_baro", "dead_baro", "dead_imu", "clip", "dropout",
    "missed_launch", "card_error", "knock_then_fly",
    "knock", "two_knocks", "grab", "grab_put_down", "pull_apart", "gust", "quiet_pad", "disarm", "reset"};

static int run_all(const char *self)
{
    unsigned failed = 0, runs = 0;
    for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); ++i) {
        for (unsigned seed = 0; seed <= 20U; ++seed) {
            fflush(NULL);
            const pid_t child = fork();
            assert(child >= 0);
            if (child == 0) {
                char number[12];
                snprintf(number, sizeof(number), "%u", seed);
                if (seed && !freopen("/dev/null", "w", stdout)) _exit(126);
                execl(self, self, all[i], seed ? number : (char *)NULL, (char *)NULL);
                _exit(127);
            }
            int status = 0;
            assert(waitpid(child, &status, 0) == child);
            ++runs;
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                ++failed;
                printf("FAILED: %s, seed %u\n", all[i], seed);
            }
        }
    }
    printf("board flights: %u of %u runs passed: the charge fired once near apogee in every flight, never on the ground\n",
           runs - failed, runs);
    return failed ? 1 : 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) return run_all(argv[0]);
    scenario = argv[1];
    if (is_case("heavy")) P.mass = 1.15;
    if (is_case("vibration")) P.vibration = 1.0;
    if (is_case("tumble")) P.tumble = 10.0;
    if (is_case("burnout_puff")) { P.puff_pa = 150; P.puff_s = 0.3; }
    if (is_case("grab") || is_case("grab_put_down")) { P.lift = 1.2; P.lean = PI / 2; }
    if (is_case("grab_put_down")) P.put_down = 8.0;
    if (is_case("pull_apart")) { P.suck_pa = 300; P.suck_at = 0.2; P.suck_s = 0.8; }
    if (is_case("two_knocks")) P.second_event = 9.0;
    if (is_case("knock_then_fly")) P.second_event = 4.0;
    if (argc > 2) {
        rng = 88675123U ^ ((uint32_t)atoi(argv[2]) * 2654435761U);
        for (int i = 0; i < 20; ++i) (void)uniform(0, 1);
        P.mass = is_case("heavy") ? uniform(1.05, 1.20) : uniform(0.85, 1.0);
        P.thrust = uniform(0.95, 1.05);
        P.tumble = is_case("tumble") ? uniform(-15, 15) : uniform(-3, 3);
        for (int i = 0; i < 3; ++i) { P.accel_bias[i] = uniform(-0.03, 0.03); P.gyro_bias[i] = uniform(-0.015, 0.015); }
        P.baro_noise = uniform(1.0, 3.0);
        if (is_case("vibration")) P.vibration = uniform(0.5, 2.0);
        if (is_case("burnout_puff")) { P.puff_pa = uniform(-250, 250); P.puff_at = uniform(-0.2, 0.3); P.puff_s = uniform(0.05, 0.6); }
        P.yank_g = uniform(2.1, 4.0); P.yank_s = uniform(0.055, 0.100);
        if (P.lift > 0) { P.lift = uniform(0.3, 2.0); P.lean = uniform(0.0, 2.6); }
        if (is_case("pull_apart")) {
            P.suck_pa = uniform(50, 600); P.suck_at = uniform(0.0, 0.5); P.suck_s = uniform(0.2, 1.2);
            if (uniform(0, 1) < 0.5) P.yank_g = 1.3;      /* too gentle for the accelerometer's launch detection */
        }
        if (is_case("grab")) { P.suck_pa = uniform(50, 600); P.suck_at = uniform(1.5, 15.0); P.suck_s = uniform(0.2, 1.2); }
        if (is_case("grab_put_down")) P.put_down = uniform(2.0, 12.0);
        if (P.second_event < 1e8) P.second_event = is_case("knock_then_fly") ? uniform(0.5, 8.0) : uniform(4.0, 14.0);
    }
    return board_main();
}
