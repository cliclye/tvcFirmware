#include "run_mode.h"

#include <math.h>

bool EasyTVC_RunModeRequest(EasyTVCRunMode *mode, const char *payload, EasyTVCFlightState state,
                            bool armed, bool recovery, const char **error)
{
    if (payload[0] < '0' || payload[0] >= '0' + (char)EASYTVC_RUN_MODE_COUNT || payload[1] != '\0') {
        *error = "PAYLOAD";
        return false;
    }
    const EasyTVCRunMode wanted = (EasyTVCRunMode)(payload[0] - '0');
    if (state != EASYTVC_FLIGHT_IDLE) { *error = "NOT_IDLE"; return false; }
    if (armed) { *error = "ARMED"; return false; }
    if (recovery) { *error = "RECOVERY"; return false; }      /* after an abnormal reset nothing may move */
    if (wanted == *mode) return true;
    if (wanted == EASYTVC_RUN_FLIGHT) { *error = "POWER_CYCLE"; return false; }   /* never back into flight */
    *mode = wanted;
    return true;
}

uint8_t EasyTVC_RunModeImage(EasyTVCRunMode mode, bool pyro_outputs_live)
{
    switch (mode) {
    case EASYTVC_RUN_BENCH:     return pyro_outputs_live ? 3U : 1U;
    case EASYTVC_RUN_CENTER:    return 4U;
    case EASYTVC_RUN_SERVOTEST: return 5U;
    default:                    return 0U;
    }
}

const char *EasyTVC_RunModeEvent(EasyTVCRunMode mode)
{
    switch (mode) {
    case EASYTVC_RUN_BENCH:     return "MODE_BENCH";
    case EASYTVC_RUN_CENTER:    return "MODE_CENTER";
    case EASYTVC_RUN_SERVOTEST: return "MODE_SERVOTEST";
    default:                    return "MODE_FLIGHT";
    }
}

/* ---- servo test pattern ---- */

#define TWO_PI_F  6.2831853f
#define GLIDE_IN_MS  500U     /* centre -> where the segment starts */
#define GLIDE_OUT_MS 400U     /* back to centre */
#define PAUSE_MS     300U

typedef enum { PAT_X, PAT_Y, PAT_CIRCLE, PAT_CIRCLE_REV, PAT_DIAG_UP, PAT_DIAG_DOWN } Pattern;
static const struct { Pattern pattern; uint8_t cycles; uint16_t cycle_ms; } segments[] = {
    {PAT_X, 5, EASYTVC_PATTERN_SWEEP_MS},        {PAT_Y, 5, EASYTVC_PATTERN_SWEEP_MS},
    {PAT_CIRCLE, 3, EASYTVC_PATTERN_LAP_MS},     {PAT_CIRCLE_REV, 3, EASYTVC_PATTERN_LAP_MS},
    {PAT_DIAG_UP, 4, EASYTVC_PATTERN_SWEEP_MS},  {PAT_DIAG_DOWN, 4, EASYTVC_PATTERN_SWEEP_MS},
};
#define SEGMENT_COUNT (sizeof(segments) / sizeof(segments[0]))

static uint32_t segment_ms(unsigned i)
{
    return GLIDE_IN_MS + (uint32_t)segments[i].cycles * segments[i].cycle_ms + GLIDE_OUT_MS + PAUSE_MS;
}

uint32_t EasyTVC_ServoPatternPeriodMs(void)
{
    uint32_t total = 0;
    for (unsigned i = 0; i < SEGMENT_COUNT; ++i) total += segment_ms(i);
    return total;
}

static void pattern_at(Pattern p, float phase, float *x, float *y)
{
    const float s = sinf(phase), c = cosf(phase), k = EASYTVC_PATTERN_COMBINED;
    switch (p) {
    case PAT_X:          *x = s;      *y = 0.0f;   break;
    case PAT_Y:          *x = 0.0f;   *y = s;      break;
    case PAT_CIRCLE:     *x = k * s;  *y = k * c;  break;
    case PAT_CIRCLE_REV: *x = k * c;  *y = k * s;  break;      /* the other way round */
    case PAT_DIAG_UP:    *x = k * s;  *y = k * s;  break;
    default:             *x = k * s;  *y = -k * s; break;
    }
}

void EasyTVC_ServoPatternAt(uint32_t elapsed_ms, float *x, float *y)
{
    uint32_t t = elapsed_ms % EasyTVC_ServoPatternPeriodMs();
    unsigned i = 0;
    while (t >= segment_ms(i)) t -= segment_ms(i++);
    const uint32_t run_ms = (uint32_t)segments[i].cycles * segments[i].cycle_ms;
    float sx, sy;                                  /* the segment's first (and last) point */
    pattern_at(segments[i].pattern, 0.0f, &sx, &sy);
    if (t < GLIDE_IN_MS) {
        const float k = (float)t / (float)GLIDE_IN_MS;
        *x = sx * k; *y = sy * k;
    } else if (t < GLIDE_IN_MS + run_ms) {
        pattern_at(segments[i].pattern, TWO_PI_F * (float)(t - GLIDE_IN_MS) / (float)segments[i].cycle_ms, x, y);
    } else if (t < GLIDE_IN_MS + run_ms + GLIDE_OUT_MS) {
        const float k = 1.0f - (float)(t - GLIDE_IN_MS - run_ms) / (float)GLIDE_OUT_MS;
        *x = sx * k; *y = sy * k;
    } else {
        *x = 0.0f; *y = 0.0f;
    }
}
