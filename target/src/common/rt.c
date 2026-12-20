#include "rt.h"
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>

int rt_set_fifo_priority(const char *who, int prio)
{
    const int lo = sched_get_priority_min(SCHED_FIFO), hi = sched_get_priority_max(SCHED_FIFO);
    if (prio < lo || prio > hi) {
        fprintf(stderr, "%s: priority %d outside SCHED_FIFO range %d..%d, keeping the default\n", who, prio, lo, hi);
        return -1;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = prio;
    const int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (e != 0) {
        fprintf(stderr, "%s: cannot use SCHED_FIFO priority %d (%s), keeping the default\n", who, prio, strerror(e));
        return -1;
    }
    fprintf(stderr, "%s: running at SCHED_FIFO priority %d\n", who, prio);
    return 0;
}
