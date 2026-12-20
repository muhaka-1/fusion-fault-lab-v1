/* M17: the cycle-timing statistics of cluster_core */
#include "test.h"
#include "cycle_stats.h"
#include <stdint.h>

static void empty_stats_have_no_percentile(void)
{
    cycle_stats_t s;
    cycle_stats_init(&s);
    CHECK_EQ(cycle_stats_percentile_us(&s, 0.99), -1);
    CHECK_NEAR(cycle_stats_mean_us(&s), 0.0, 0.0);
}

static void early_wakeups_count_as_on_time(void)
{
    cycle_stats_t s;
    cycle_stats_init(&s);
    cycle_stats_add(&s, -30, 10000);
    CHECK_EQ(s.n, 1);
    CHECK_EQ(s.max_late_us, 0);
    CHECK_EQ(s.bins[0], 1);
}

static void overrun_is_a_whole_period_late(void)
{
    cycle_stats_t s;
    cycle_stats_init(&s);
    cycle_stats_add(&s, 9999, 10000);
    CHECK_EQ(s.overruns, 0);
    cycle_stats_add(&s, 10000, 10000);
    cycle_stats_add(&s, 25000, 10000);
    CHECK_EQ(s.overruns, 2);
    CHECK_EQ(s.max_late_us, 25000);
    CHECK_EQ(s.bins[CYCLE_BINS], 2);                 /* >= 10 ms goes to the overflow bin */
}

static void percentiles_use_bin_upper_edges(void)
{
    cycle_stats_t s;
    cycle_stats_init(&s);
    for (int i = 0; i < 990; ++i) cycle_stats_add(&s, 20, 10000);     /* bin 0: 0-50 us */
    for (int i = 0; i < 10; ++i) cycle_stats_add(&s, 1234, 10000);    /* bin 24: 1200-1250 us */
    CHECK_EQ(cycle_stats_percentile_us(&s, 0.50), 50);
    CHECK_EQ(cycle_stats_percentile_us(&s, 0.99), 50);                /* the 990th of 1000 is still in bin 0 */
    CHECK_EQ(cycle_stats_percentile_us(&s, 0.995), 1250);
    CHECK_EQ(cycle_stats_percentile_us(&s, 1.0), 1250);
    CHECK_NEAR(cycle_stats_mean_us(&s), (990 * 20 + 10 * 1234) / 1000.0, 1e-9);
}

static void percentile_in_overflow_bin_says_so(void)
{
    cycle_stats_t s;
    cycle_stats_init(&s);
    cycle_stats_add(&s, 50000, 10000);
    CHECK(cycle_stats_percentile_us(&s, 0.5) == INT64_MAX);
}

void suite_cycle(void)
{
    RUN(empty_stats_have_no_percentile);
    RUN(early_wakeups_count_as_on_time);
    RUN(overrun_is_a_whole_period_late);
    RUN(percentiles_use_bin_upper_edges);
    RUN(percentile_in_overflow_bin_says_so);
}
