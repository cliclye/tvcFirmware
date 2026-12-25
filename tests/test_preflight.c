/* Host-only board regression. Compile the production loop and timer driver
 * against memory-backed registers, a synthetic SD card and a fake clock.
 * Each scenario starts with clean C static storage in its own process. */
#include <assert.h>
#include <stdlib.h>

#define main board_main
#include "../Core/Src/main.c"
#undef main

#undef STM32_TIM3
#undef STM32_TIM4
#undef STM32_RCC
static STM32_TIM_TypeDef timer3, timer4;
static STM32_RCC_TypeDef clock_regs;
#define STM32_TIM3 (&timer3)
#define STM32_TIM4 (&timer4)
#define STM32_RCC (&clock_regs)
#define EasyTVC_PWM_Init timer_init
#define EasyTVC_PWM_SetChannel timer_set
#include "../Core/Src/pwm_driver.c"
#undef EasyTVC_PWM_Init
#undef EasyTVC_PWM_SetChannel

static const char *scenario;
static bool is_case(const char *name) { return strcmp(scenario, name) == 0; }
static uint32_t clock_us;
static uint8_t sectors[2][DATA_LOGGER_SECTOR_SIZE];
static bool read_both, saw_pulse[2];
static uint16_t last_pulse[2];
static EasyTVCTunables stored;

/* A monotonic fake clock with a 100 us polling increment. No real sleeps. */
bool STM32_SystemInit(void) { return true; }
bool STM32_ResetWasAbnormal(void) { return is_case("reset"); }
void STM32_DelayMilliseconds(uint32_t ms) { clock_us += ms * 1000U; }
uint32_t STM32_Micros(void) { clock_us += 100U; return clock_us; }
uint32_t STM32_Millis(void) { return clock_us / 1000U; }
void STM32_WatchdogStart(void) {}
void STM32_WatchdogFeed(void) { if (clock_us > 30000000U) abort(); }

void EasyTVC_GPIO_Init(void) {}
void EasyTVC_GPIO_HaltClockFault(void) { abort(); }
void EasyTVC_GPIO_LedSet(uint8_t led, bool on) { (void)led; (void)on; }
uint8_t EasyTVC_GPIO_ContinuityBits(void) { return 0; }
void EasyTVC_GPIO_PyroWrite(uint8_t n, bool on) { (void)n; assert(!on); }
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
uint16_t EasyTVC_ADC_VddaMv(uint16_t v) { (void)v; return 3300; }
void EasyTVC_USART2_Init(void) {}
void EasyTVC_UART4_Init(void) {}
int EasyTVC_USART2_Receive(uint8_t *p, size_t n) { (void)p; (void)n; return 0; }
size_t EasyTVC_USART2_QueueFree(void) { return 0; }
bool EasyTVC_USART2_QueueAll(const uint8_t *p, size_t n) { (void)p; (void)n; return true; }

void EasyTVC_PWM_Init(void)
{
    timer_init();
    assert(!timer3.CCR[2] && !timer3.CCR[3] && !timer4.CCR[2] && !timer4.CCR[3]);
}

static bool silent_boot(void)
{
    return is_case("sd_absent") || is_case("corrupt") || is_case("incompatible") ||
           is_case("bad_range") || is_case("reset");
}

void EasyTVC_PWM_SetChannel(uint8_t channel, uint16_t pulse)
{
    timer_set(channel, pulse);
    const STM32_TIM_TypeDef *timer = channel <= 2U ? &timer3 : &timer4;
    assert(timer->CCR[2U + ((channel - 1U) % 2U)] == pulse);
    if (channel != EASYTVC_SERVO_A_CHANNEL && channel != EASYTVC_SERVO_B_CHANNEL) return;
    const unsigned i = channel == EASYTVC_SERVO_A_CHANNEL ? 0 : 1;
    last_pulse[i] = pulse;
    if (!pulse) return;
    assert(read_both && !silent_boot());
    if (!saw_pulse[i]) assert(pulse == stored.center_us[i]);
    saw_pulse[i] = true;
    const EasyTVCSettings boot = settings_from(&stored);
    if (!tick) assert(pulse >= boot.servo[i].minimum_us && pulse <= boot.servo[i].maximum_us);
}

bool DataLogger_Init(DataLogger *l, const char *header)
{
    (void)header;
    l->initialized = !is_case("sd_absent");
    l->end_sector = DATA_LOGGER_SESSION_SECTORS;
    l->region_full = is_case("sd_full");
    stored = compiled_tunables();
    const uint32_t base = EasyTVC_TunablesCrc(&stored);
    /* Non-default centres from the v5.7 log are a test fixture only. */
    if (stored.center_us[0] == 1500 && stored.center_us[1] == 1500 &&
        servo_limits.min_us[0] == 1250 && servo_limits.min_us[1] == 1250) {
        stored.center_us[0] = 1305;
        stored.center_us[1] = 1365;
    }
    if (is_case("bad_range")) stored.center_us[0] = 0;
    EasyTVC_TunablesEncode(&stored, base ^ (uint32_t)is_case("incompatible"), 1, sectors[1]);
    if (is_case("corrupt")) sectors[1][20] ^= 1U;
    return l->initialized;
}
bool DataLogger_ReadReserved(DataLogger *l, uint32_t s, uint8_t *data)
{
    const uint32_t index = s - EASYTVC_TUNABLES_SECTOR;
    if (!l->initialized || index > 1U) return false;
    memcpy(data, sectors[index], sizeof(sectors[index]));
    if (index == 1U) read_both = true;
    return true;
}
bool DataLogger_WriteReserved(DataLogger *l, uint32_t s, const uint8_t *data)
{
    const uint32_t index = s - EASYTVC_TUNABLES_SECTOR;
    if (!l->initialized || index > 1U) return false;
    memcpy(sectors[index], data, sizeof(sectors[index]));
    return true;
}
bool DataLogger_ReadSector(DataLogger *l, uint32_t s, uint8_t *data)
{ (void)l; (void)s; (void)data; return false; }
bool DataLogger_Flush(DataLogger *l) { (void)l; return true; }
void DataLogger_Poll(DataLogger *l) { (void)l; }
bool DataLogger_Log(DataLogger *l, const TelemetryRecord *r)
{
    if (silent_boot()) assert(r->servo_us[0] == 0 && r->servo_us[1] == 0);
    return !l->region_full;
}
void EasyTVC_Bme280Init(EasyTVCBme280 *d, EasyTVCBus *b) { (void)d; (void)b; }
bool EasyTVC_Bme280Probe(EasyTVCBme280 *d) { (void)d; return !is_case("no_baro"); }
bool EasyTVC_Bme280Configure(EasyTVCBme280 *d) { (void)d; return true; }
bool EasyTVC_Bme280Read(EasyTVCBme280 *d) { d->pressure = 101325U; return true; }
void EasyTVC_Bmi088Init(EasyTVCBmi088 *d, EasyTVCBus *a, EasyTVCBus *g)
{ (void)d; (void)a; (void)g; }
bool EasyTVC_Bmi088Probe(EasyTVCBmi088 *d) { (void)d; return true; }
bool EasyTVC_Bmi088Configure(EasyTVCBmi088 *d) { d->accel_ok = d->gyro_ok = true; return true; }
bool EasyTVC_Bmi088Read(EasyTVCBmi088 *d)
{
    d->accel_m_s2[(EASYTVC_NOSE_AXIS - 1) / 2] = EASYTVC_NOSE_AXIS % 2 ? GRAVITY : -GRAVITY;
    return true;
}

/* This hook runs at the end of each loop iteration. No actual transport. */
void EasyTVC_GPIO_BuzzerSet(bool on)
{
    (void)on;
    if (!tick) return;
    char reply[EASYTVC_LINK_MAX_PAYLOAD + 1U] = {0};
    assert(app.flight.state == EASYTVC_FLIGHT_IDLE && !pad.armed);
    if (tick == 20U) {
        assert(saw_pulse[0] == !silent_boot() && saw_pulse[1] == !silent_boot());
        if (silent_boot() || is_case("no_baro") || (is_case("sd_full") && EASYTVC_REQUIRE_SD) ||
            (!EASYTVC_CHUTE_CHANNEL && !(EASYTVC_PYRO_CHUTE_CHANNEL && EASYTVC_PYRO_OUTPUTS_COMPILED_IN))) {
            assert(!link_view.flight_ready);
            assert(!link_handle(NULL, "ARM", "-", reply, sizeof(reply)));
            assert(!link_handle(NULL, "ARMOVR", "-", reply, sizeof(reply)));
            assert(!arm_request && !pad.forced);
            if (!EASYTVC_CHUTE_CHANNEL && !EASYTVC_PYRO_OUTPUTS_COMPILED_IN)
                assert(strcmp(reply, "NO_RECOVERY") == 0);
        }
        if (is_case("valid")) {
            assert(tun_from_link && last_pulse[0] == stored.center_us[0] && last_pulse[1] == stored.center_us[1]);
            assert(link_handle(NULL, "TRIM", "5,5", reply, sizeof(reply)));
        }
    }
    if (is_case("valid")) {
        if (tick == 21U) {
            assert(preview_active() && last_pulse[0] == stored.center_us[0] + 5);
            EasyTVCTunables next = stored;
            next.center_us[0] += 5;
            next.center_us[1] += 5;
            char request[EASYTVC_LINK_MAX_PAYLOAD + 1U];
            assert(EasyTVC_TunablesFormat(&next, request, sizeof(request)));
            assert(link_handle(NULL, "SETCFG", request, reply, sizeof(reply)));
            assert(!preview_active());
        } else if (tick == 22U) {
            assert(last_pulse[0] == stored.center_us[0] + 5 && last_pulse[1] == stored.center_us[1] + 5);
            assert(link_handle(NULL, "CFGRESET", "-", reply, sizeof(reply)));
            assert(!preview_active() && !tun_from_link);
        } else if (tick > 22U) {
            assert(!link_view.flight_ready && last_pulse[0] == 0 && last_pulse[1] == 0);
        }
    }
    if (tick == 100U) exit(0);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    scenario = argv[1];
    return board_main();
}
