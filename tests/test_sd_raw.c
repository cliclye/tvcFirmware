#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "data_logger.h"
#include "sd_raw.h"
#include "spi_driver.h"
#include "stm32f4xx.h"

/* The real sd_raw.c and data_logger.c against a simulated SD card in SPI mode, with a simulated
 * clock: one byte takes 1 us. Checks what the control loop feels, i.e. how long a call blocks. */
#define SECTORS (DATA_LOGGER_FIRST_SESSION + 2U * DATA_LOGGER_SESSION_SECTORS)
#define NEVER UINT64_MAX

static uint8_t card[SECTORS][512];
static uint64_t now_us, busy_until_us, last_feed_us, longest_unfed_us;
static bool selected;
static uint8_t command[6], reply[8 + 512 + 2];
static unsigned command_n, reply_n, reply_at, data_n;
static uint8_t incoming[514];
static uint32_t write_sector;
static enum { CARD_IDLE, CARD_WAIT_TOKEN, CARD_DATA } mode;

uint32_t STM32_Millis(void) { return (uint32_t)(now_us / 1000U); }
void STM32_WatchdogFeed(void)
{
    if (now_us - last_feed_us > longest_unfed_us) longest_unfed_us = now_us - last_feed_us;
    last_feed_us = now_us;
}
void STM32_DelayMilliseconds(uint32_t ms) { now_us += ms * 1000U; STM32_WatchdogFeed(); }
void EasyTVC_SPI3_SetFast(bool fast) { (void)fast; }
void EasyTVC_SPI3_CS_SD_Set(bool high) { selected = !high; if (high) command_n = 0; }

static void answer(const uint8_t *bytes, unsigned n) { memcpy(reply, bytes, n); reply_n = n; reply_at = 0; }

static void run_command(void)
{
    const uint8_t cmd = command[0] & 0x3FU;
    const uint32_t arg = (uint32_t)command[1] << 24 | (uint32_t)command[2] << 16 | (uint32_t)command[3] << 8 | command[4];
    const uint8_t ok = 0x00U, idle = 0x01U;
    if (cmd == 0) answer(&idle, 1);
    else if (cmd == 8) answer((const uint8_t[]){0x01, 0, 0, 0x01, 0xAA}, 5);
    else if (cmd == 58) answer((const uint8_t[]){0x00, 0x40, 0, 0, 0}, 5);
    else if (cmd == 17) {
        assert(arg < SECTORS);
        reply[0] = 0; reply[1] = 0xFE; memcpy(&reply[2], card[arg], 512); reply_n = 516; reply_at = 0;
    } else if (cmd == 24) { assert(arg < SECTORS); write_sector = arg; mode = CARD_WAIT_TOKEN; answer(&ok, 1); }
    else answer(&ok, 1);
}

uint8_t EasyTVC_SPI3_TransferByte(uint8_t out)
{
    ++now_us;
    if (!selected) return 0xFFU;
    if (now_us < busy_until_us) return 0x00U;             /* programming: DO held low, input ignored */
    if (reply_at < reply_n) return reply[reply_at++];
    if (mode == CARD_WAIT_TOKEN) { if (out == 0xFEU) { mode = CARD_DATA; data_n = 0; } return 0xFFU; }
    if (mode == CARD_DATA) {
        incoming[data_n++] = out;
        if (data_n == 514U) {
            const uint8_t accepted = 0xE5U;
            memcpy(card[write_sector], incoming, 512);
            mode = CARD_IDLE;
            answer(&accepted, 1);
        }
        return 0xFFU;
    }
    if (command_n == 0 && (out & 0xC0U) != 0x40U) return 0xFFU;
    command[command_n++] = out;
    if (command_n == 6U) { command_n = 0; run_command(); }
    return 0xFFU;
}

static DataLogger l;

static void start(void)
{
    memset(card, 0xFF, sizeof(card));
    now_us = busy_until_us = last_feed_us = longest_unfed_us = 0;
    selected = false; command_n = reply_n = reply_at = data_n = 0; mode = CARD_IDLE;
    assert(DataLogger_Init(&l, "mode=flight"));
    STM32_WatchdogFeed();
    longest_unfed_us = 0;
}

/* Like main.c: every 5 ms feed, log one record, poll. Returns the longest time in the logger. */
static uint64_t fly(unsigned ticks, uint32_t *n)
{
    uint64_t worst = 0;
    for (unsigned i = 0; i < ticks; ++i) {
        STM32_WatchdogFeed();
        const uint64_t before = now_us;
        TelemetryRecord r;
        memset(&r, 0, sizeof(r));
        r.timestamp = (*n)++;
        r.marker = TELEMETRY_MARKER;
        DataLogger_Poll(&l);
        (void)DataLogger_Log(&l, &r);
        if (now_us - before > worst) worst = now_us - before;
        if (now_us - before < 5000U) now_us = before + 5000U;
    }
    return worst;
}

/* The card goes away for 3 s in flight (wear levelling, a tired card). The control loop must not
 * notice, and logging must carry on afterwards. */
static void test_card_busy_for_seconds_never_blocks_the_loop(void)
{
    start();
    uint32_t n = 0;
    assert(fly(400, &n) < 2000U);
    const uint32_t dropped = l.dropped_records;
    assert(dropped == 0 && l.write_errors == 0);
    busy_until_us = now_us + 3000000U;
    const uint64_t worst = fly(700, &n);
    printf("card busy 3 s: longest call %.1f ms, longest without a watchdog feed %.1f ms\n",
           (double)worst / 1000.0, (double)longest_unfed_us / 1000.0);
    assert(worst < 2000U);
    assert(longest_unfed_us < 10000U);
    /* it recovers: the last records reach the card */
    assert(fly(400, &n) < 2000U);
    assert(DataLogger_Flush(&l));
    (void)fly(20, &n);
    bool found = false;
    for (uint32_t s = DATA_LOGGER_FIRST_SESSION + 1U; s < l.current_sector; ++s) {
        TelemetryRecord r;
        memcpy(&r, card[s], sizeof(r));
        if (r.marker == TELEMETRY_MARKER && r.timestamp > 1100U) found = true;
    }
    assert(found);
}

/* A card that never comes back: records are dropped and counted, nothing else happens. */
static void test_dead_card_never_blocks_the_loop(void)
{
    start();
    uint32_t n = 0;
    (void)fly(100, &n);
    busy_until_us = NEVER;
    assert(fly(4000, &n) < 2000U);
    assert(longest_unfed_us < 10000U);
    assert(l.dropped_records > 0U && l.write_errors > 0U);   /* write_errors blocks arming */

    /* the same, but dying in the middle of a write */
    start();
    n = 0;
    (void)fly(16, &n);
    while (!l.write_in_flight) (void)fly(1, &n);
    busy_until_us = NEVER;
    assert(fly(4000, &n) < 2000U);
    assert(longest_unfed_us < 10000U);
    assert(l.dropped_records > 0U && l.write_errors > 0U);
}

/* Settings are saved with blocking calls while IDLE: they wait for a slow card, never report a
 * write that did not happen, and keep the watchdog fed. */
static void test_blocking_write_waits_and_tells_the_truth(void)
{
    uint8_t sector[512], back[512];
    memset(sector, 0x5A, sizeof(sector));
    start();
    busy_until_us = now_us + 200000U;
    assert(DataLogger_WriteReserved(&l, 10, sector));
    assert(DataLogger_ReadReserved(&l, 10, back) && memcmp(sector, back, 512) == 0);
    assert(longest_unfed_us < 100000U);

    start();
    busy_until_us = NEVER;
    assert(!DataLogger_WriteReserved(&l, 11, sector));
    assert(!DataLogger_ReadReserved(&l, 11, back));
    assert(card[11][0] == 0xFFU);
    STM32_WatchdogFeed();
    assert(longest_unfed_us < 100000U);
}

int main(void)
{
    test_card_busy_for_seconds_never_blocks_the_loop();
    test_dead_card_never_blocks_the_loop();
    test_blocking_write_waits_and_tells_the_truth();
    puts("sd card tests passed");
    return 0;
}
