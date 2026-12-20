/* cluster_core: the decision process. Runs a 10 ms cycle on CLOCK_MONOTONIC.
 *
 *   cluster_core [-v] [--prio N] [--version]
 *     -v        print lamp changes, and the cycle timing every 10 s
 *     --prio N  run at SCHED_FIFO priority N (M17: on QNX e.g. 20; on Linux needs root/rtprio)
 *
 * M17: it also measures how late every cycle starts (cycle_stats.c) and prints that when it stops.
 */
#include "canbus.h"
#include "clock.h"
#include "cluster_core.h"
#include "cycle_stats.h"
#include "rt.h"
#include "version.h"
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile sig_atomic_t stop;
static void on_signal(int s) { (void)s; stop = 1; }

static void print_timing(const cycle_stats_t *s)
{
    const int64_t p99 = cycle_stats_percentile_us(s, 0.99), p999 = cycle_stats_percentile_us(s, 0.999);
    fprintf(stderr, "cluster_core: cycles %llu, late mean %.0f us, p99 <%s%lld us, p99.9 <%s%lld us, max %lld us, overruns %llu\n",
            (unsigned long long)s->n, cycle_stats_mean_us(s),
            p99 == INT64_MAX ? "=" : "", (long long)(p99 == INT64_MAX ? CYCLE_BINS * CYCLE_BIN_US : p99),
            p999 == INT64_MAX ? "=" : "", (long long)(p999 == INT64_MAX ? CYCLE_BINS * CYCLE_BIN_US : p999),
            (long long)s->max_late_us, (unsigned long long)s->overruns);
}

int main(int argc, char **argv)
{
    int verbose = 0, prio = 0;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "-v")) verbose = 1;
        else if (!strcmp(argv[i], "--prio") && i + 1 < argc) prio = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--version")) { printf("cluster_core %s\n", FC_VERSION); return 0; }
        else { fprintf(stderr, "usage: cluster_core [-v] [--prio N] [--version]\n"); return 2; }
    }
    if (prio > 0) rt_set_fifo_priority("cluster_core", prio);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    canbus_t bus;
    if (canbus_open(&bus) != 0) return 1;
    cluster_core_t c;
    int64_t next = clock_now_us();
    core_init(&c, next / 1000);
    fprintf(stderr, "cluster_core %s: running, %d ms cycle\n", FC_VERSION, CORE_TICK_MS);
    uint8_t last_lamps = 0xFF;
    cycle_stats_t timing;
    cycle_stats_init(&timing);
    int64_t last_report = next;
    while (!stop) {
        next += CORE_TICK_MS * 1000;
        /* drain the bus until the next cycle starts. poll() only knows whole milliseconds, so it
         * waits for the whole milliseconds that are left and clock_nanosleep (microseconds) does
         * the rest. Rounding up instead made every cycle start 0-1 ms late (M17, cycle_stats). */
        for (;;) {
            const int64_t left = next - clock_now_us();
            if (left <= 0) break;
            can_frame_t f;
            if (left < 1000) {
                int r;
                while ((r = canbus_recv(&bus, &f, 0)) == 1) core_on_frame(&c, &f, clock_now_us() / 1000);
                if (r < 0) { perror("cluster_core: recv"); stop = 1; }
                clock_sleep_until_us(next);
                break;
            }
            const int r = canbus_recv(&bus, &f, (int)(left / 1000));
            if (r < 0) { perror("cluster_core: recv"); stop = 1; break; }
            if (r == 1) core_on_frame(&c, &f, clock_now_us() / 1000);
        }
        const int64_t now = clock_now_us();
        cycle_stats_add(&timing, now - next, CORE_TICK_MS * 1000);
        if (verbose && now - last_report >= 10000000) { print_timing(&timing); last_report = now; }
        if (now - next > 50000) next = now;            /* far behind (debugger, suspend): resync */
        can_frame_t out[2];
        if (core_tick(&c, now / 1000, out) == 2) {
            canbus_send(&bus, &out[0]);
            canbus_send(&bus, &out[1]);
            if (verbose && (out[0].data[6] & ~(LAMP_LEFT | LAMP_RIGHT)) != last_lamps) {
                last_lamps = out[0].data[6] & ~(LAMP_LEFT | LAMP_RIGHT);
                fprintf(stderr, "cluster_core: lamps 0x%02x lamps2 0x%02x\n", out[0].data[6], out[0].data[7]);
            }
        }
    }
    canbus_close(&bus);
    print_timing(&timing);
    fprintf(stderr, "cluster_core: stopped (ECU rejected crc/seq/range/rate %u/%u/%u/%u, timeouts ecu/input/nav %u/%u/%u)\n",
            c.stats.ecu_rejected_crc, c.stats.ecu_rejected_seq, c.stats.ecu_rejected_range, c.stats.ecu_rejected_rate,
            c.stats.ecu_timeouts, c.stats.input_timeouts, c.stats.nav_timeouts);
    return 0;
}
