/* M17: how late does a periodic task start its cycle? On a desktop OS the 10 ms cycle of
 * cluster_core can start milliseconds late when the machine is busy; on QNX with a real-time
 * priority it should not. This module only counts; it never changes what the core does.
 *
 *   lateness = the time the cycle's work starts - the time it was scheduled to start
 *   overrun  = a cycle that started a whole period (or more) late: one cycle was effectively lost
 *
 * Pure C, no clock inside: the caller passes the lateness, so the tests can feed exact values. */
#ifndef CYCLE_STATS_H
#define CYCLE_STATS_H
#include <stdint.h>

#define CYCLE_BIN_US 50                    /* histogram resolution */
#define CYCLE_BINS   200                   /* 0 .. 10 ms in 50 us bins, plus one overflow bin */

typedef struct {
    uint64_t n;                            /* cycles counted */
    uint64_t overruns;                     /* lateness >= period */
    int64_t max_late_us;
    double sum_late_us;
    uint32_t bins[CYCLE_BINS + 1];         /* last bin: everything >= 10 ms */
} cycle_stats_t;

void cycle_stats_init(cycle_stats_t *s);
/* negative lateness (woke early) counts as 0 */
void cycle_stats_add(cycle_stats_t *s, int64_t late_us, int64_t period_us);
/* p in [0, 1]: the upper edge of the bin holding the p-quantile, -1 when empty,
 * INT64_MAX when the quantile lies in the overflow bin */
int64_t cycle_stats_percentile_us(const cycle_stats_t *s, double p);
double cycle_stats_mean_us(const cycle_stats_t *s);

#endif
