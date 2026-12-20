#include "cycle_stats.h"
#include <string.h>

void cycle_stats_init(cycle_stats_t *s) { memset(s, 0, sizeof *s); }

void cycle_stats_add(cycle_stats_t *s, int64_t late_us, int64_t period_us)
{
    if (late_us < 0) late_us = 0;
    s->n++;
    s->sum_late_us += (double)late_us;
    if (late_us > s->max_late_us) s->max_late_us = late_us;
    if (period_us > 0 && late_us >= period_us) s->overruns++;
    const int64_t b = late_us / CYCLE_BIN_US;
    s->bins[b < CYCLE_BINS ? b : CYCLE_BINS]++;
}

int64_t cycle_stats_percentile_us(const cycle_stats_t *s, double p)
{
    if (s->n == 0) return -1;
    if (p < 0) p = 0;
    if (p > 1) p = 1;
    /* the smallest bin whose cumulative count reaches ceil(p * n) (at least 1) */
    uint64_t need = (uint64_t)((double)s->n * p);
    if ((double)need < (double)s->n * p) need++;
    if (need == 0) need = 1;
    uint64_t c = 0;
    for (int b = 0; b <= CYCLE_BINS; ++b) {
        c += s->bins[b];
        if (c >= need) return b < CYCLE_BINS ? (int64_t)(b + 1) * CYCLE_BIN_US : INT64_MAX;
    }
    return INT64_MAX;
}

double cycle_stats_mean_us(const cycle_stats_t *s) { return s->n ? s->sum_late_us / (double)s->n : 0.0; }
