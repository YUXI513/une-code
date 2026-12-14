#ifndef BUCK_DISPLAY_FILTER_H
#define BUCK_DISPLAY_FILTER_H

#include <math.h>
#include <stdint.h>

/* OLED/VOFA statistics only; never use these values for PID or protection. */
#define BUCK_DISPLAY_FILTER_TAU_MS 200.0f
#define BUCK_CURRENT_DISPLAY_FILTER_TAU_MS 200.0f
#define BUCK_DISPLAY_STALE_MS      30U
#define BUCK_DISPLAY_WINDOW_SAMPLES 100U
#define BUCK_STATS_WINDOW_SAMPLES 100U
#define BUCK_DISPLAY_SECOND_STAGE_MS 500.0f
#define BUCK_DISPLAY_VOLTAGE_ZERO_V 0.10f
#define BUCK_DISPLAY_CURRENT_ZERO_A 0.02f
#define BUCK_DISPLAY_VOLTAGE_HYST_V 0.02f
#define BUCK_DISPLAY_CURRENT_HYST_A 0.005f
#define BUCK_DISPLAY_DIGIT_CONFIRM_MS 800U
#define BUCK_DISPLAY_DIGIT_FAST_CHANGE 3

typedef struct
{
    float samples[BUCK_STATS_WINDOW_SAMPLES];
    uint32_t last_ms;
    uint32_t count;
    uint32_t next;
    uint32_t source;
    float shown;
    uint32_t shown_ms;
    uint32_t shown_ready;
} BuckDisplayFilter;

typedef struct { float mean, standard_deviation, peak_to_peak; uint32_t count; } BuckDisplayStats;
typedef struct { uint32_t zero_latched, ready; } BuckDisplayDeadzone;
extern volatile float buck_input_voltage_display, buck_output_voltage_display;
extern volatile float buck_input_current_display, buck_output_current_display;
extern volatile BuckDisplayStats buck_signal_stats[4];

static inline void BuckDisplayFilter_Reset(BuckDisplayFilter *filter)
{
    filter->count = 0U;
    filter->next = 0U;
    filter->shown_ready = 0U;
}

/* Keep one second of 10 ms samples; the OLED also smooths the window mean. */
static inline float BuckDisplayFilter_UpdateWithTau(BuckDisplayFilter *filter,
                                                     float sample, uint32_t now,
                                                     uint32_t source,
                                                     float time_constant_ms)
{
    (void)time_constant_ms;
    if (!isfinite(sample))
    {
        BuckDisplayFilter_Reset(filter);
        return NAN;
    }
    if (filter->count != 0U && ((uint32_t)(now - filter->last_ms) > BUCK_DISPLAY_STALE_MS
                                || source != filter->source))
        BuckDisplayFilter_Reset(filter);
    filter->samples[filter->next] = sample;
    filter->next = (filter->next + 1U) % BUCK_STATS_WINDOW_SAMPLES;
    if (filter->count < BUCK_STATS_WINDOW_SAMPLES) ++filter->count;
    filter->last_ms = now;
    filter->source = source;
    return sample;
}

static inline float BuckDisplayFilter_Update(BuckDisplayFilter *filter,
                                              float sample, uint32_t now,
                                              uint32_t source)
{
    return BuckDisplayFilter_UpdateWithTau(filter, sample, now, source,
                                            BUCK_DISPLAY_FILTER_TAU_MS);
}

static inline float BuckDisplayFilter_Get(BuckDisplayFilter *filter, uint32_t now)
{
    if (filter->count == 0U || (uint32_t)(now - filter->last_ms) > BUCK_DISPLAY_STALE_MS)
    {
        BuckDisplayFilter_Reset(filter);
        return NAN;
    }
    uint32_t count = filter->count < BUCK_DISPLAY_WINDOW_SAMPLES
        ? filter->count : BUCK_DISPLAY_WINDOW_SAMPLES;
    double sum = 0.0;
    for (uint32_t index = 0U; index < count; ++index)
        sum += filter->samples[(filter->next + BUCK_STATS_WINDOW_SAMPLES - 1U - index)
                               % BUCK_STATS_WINDOW_SAMPLES];
    float mean = (float)(sum / (double)count);
    if (filter->shown_ready == 0U)
    {
        filter->shown = mean;
        filter->shown_ms = now;
        filter->shown_ready = 1U;
    }
    else if (now != filter->shown_ms)
    {
        uint32_t elapsed = now - filter->shown_ms;
        float alpha = (float)elapsed / (BUCK_DISPLAY_SECOND_STAGE_MS + (float)elapsed);
        filter->shown += alpha * (mean - filter->shown);
        filter->shown_ms = now;
    }
    return filter->shown;
}

static inline BuckDisplayStats BuckDisplayFilter_GetStats(BuckDisplayFilter *filter, uint32_t now)
{
    BuckDisplayStats stats = {NAN, NAN, NAN, 0U};
    if (filter->count == 0U || (uint32_t)(now - filter->last_ms) > BUCK_DISPLAY_STALE_MS)
        return stats;
    double sum = 0.0, sum_sq = 0.0;
    float minimum = INFINITY, maximum = -INFINITY;
    for (uint32_t index = 0U; index < filter->count; ++index)
    {
        float value = filter->samples[index];
        sum += value;
        sum_sq += (double)value * (double)value;
        if (value < minimum) minimum = value;
        if (value > maximum) maximum = value;
    }
    stats.count = filter->count;
    double mean = sum / (double)filter->count;
    double variance = sum_sq / (double)filter->count - mean * mean;
    stats.mean = (float)mean;
    stats.standard_deviation = sqrtf((float)(variance > 0.0 ? variance : 0.0));
    stats.peak_to_peak = maximum - minimum;
    return stats;
}

static inline float BuckDisplayDeadzone_Apply(BuckDisplayDeadzone *state, float value,
                                               float threshold, float hysteresis)
{
    if (!isfinite(value)) { state->ready = 0U; return NAN; }
    float magnitude = fabsf(value);
    if (state->ready == 0U) { state->zero_latched = magnitude <= threshold; state->ready = 1U; }
    else if (state->zero_latched != 0U && magnitude > threshold + hysteresis)
        state->zero_latched = 0U;
    else if (state->zero_latched == 0U && magnitude < threshold - hysteresis)
        state->zero_latched = 1U;
    return state->zero_latched != 0U ? 0.0f : value;
}

/* Stabilize only the OLED's last digit. One/two centivolt changes need a
 * consistent candidate for 800 ms; >= 0.03 V follows the existing filter.
 * Caller supplies fresh filtered values. NAN immediately clears history. */
typedef struct
{
    int32_t shown;
    int32_t pending;
    uint32_t pending_since;
    uint32_t ready;
    uint32_t source;
} BuckDisplayDigits;

static inline float BuckDisplayDigits_Update(BuckDisplayDigits *digits,
                                              float voltage, uint32_t now,
                                              uint32_t source)
{
    /* ADC/divider-derived voltages are bounded well inside int32 range. */
    if (!isfinite(voltage) || fabsf(voltage) > 1000000.0f)
    {
        digits->ready = 0U;
        return NAN;
    }
    int32_t candidate = (int32_t)lroundf(voltage * 100.0f);
    if (digits->ready == 0U || source != digits->source)
    {
        digits->shown = candidate;
        digits->pending = candidate;
        digits->pending_since = now;
        digits->source = source;
        digits->ready = 1U;
    }
    else
    {
        int32_t change = candidate - digits->shown;
        if (change >= BUCK_DISPLAY_DIGIT_FAST_CHANGE || change <= -BUCK_DISPLAY_DIGIT_FAST_CHANGE)
        {
            digits->shown = candidate;
            digits->pending = candidate;
            digits->pending_since = now;
        }
        else if (candidate == digits->shown || candidate != digits->pending)
        {
            digits->pending = candidate;
            digits->pending_since = now;
        }
        else if ((uint32_t)(now - digits->pending_since) >= BUCK_DISPLAY_DIGIT_CONFIRM_MS)
            digits->shown = candidate;
    }
    return (float)digits->shown * 0.01f;
}

#endif
