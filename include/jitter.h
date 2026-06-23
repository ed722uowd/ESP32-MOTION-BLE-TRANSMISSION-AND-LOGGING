#pragma once

#include <stdint.h>
#include <stdlib.h>
#include "config.h"

typedef struct {
    int32_t  deltas[JITTER_TRACK_SAMPLES]; // signed deviation from nominal (µs)
    uint32_t idx;                           // rolling write index
    uint32_t count;                         // total samples seen

    int32_t  min_dev;   // most negative deviation (µs)
    int32_t  max_dev;   // most positive deviation (µs)
    int32_t  sum_abs;   // sum of |delta| in current window (for MAD)
    int64_t  last_ts;   // last sample timestamp (µs)
    int32_t  nominal_us; // expected interval in µs
} JitterTracker_t;

static inline void jitter_init(JitterTracker_t *j, int32_t rate_hz)
{
    for (int i = 0; i < JITTER_TRACK_SAMPLES; i++) j->deltas[i] = 0;
    j->idx        = 0;
    j->count      = 0;
    j->min_dev    = 0;
    j->max_dev    = 0;
    j->sum_abs    = 0;
    j->last_ts    = 0;
    j->nominal_us = 1000000 / rate_hz;
}

static inline void jitter_record(JitterTracker_t *j, int64_t now_us)
{
    if (j->last_ts == 0) {
        j->last_ts = now_us;
        return;
    }
    int32_t interval = (int32_t)(now_us - j->last_ts); // interval b/w sampling
    int32_t delta    = interval - j->nominal_us; // delta from true interval sampling vs ideal interval
    j->last_ts       = now_us;

    // Remove contribution of the sample being overwritten
    j->sum_abs -= abs(j->deltas[j->idx]);
    j->deltas[j->idx] = delta;
    j->sum_abs += abs(delta);
    j->idx = (j->idx + 1) % JITTER_TRACK_SAMPLES;
    j->count++;

    if (delta < j->min_dev) j->min_dev = delta;
    if (delta > j->max_dev) j->max_dev = delta;
}

// Returns mean absolute deviation of the rolling window (µs)
static inline int32_t jitter_mad(const JitterTracker_t *j)
{
    uint32_t n = (j->count < JITTER_TRACK_SAMPLES) ? j->count : JITTER_TRACK_SAMPLES;
    if (n == 0) return 0;
    return j->sum_abs / (int32_t)n;
}

// Returns peak-to-peak jitter (µs)
static inline int32_t jitter_peak(const JitterTracker_t *j)
{
    return j->max_dev - j->min_dev;
}
