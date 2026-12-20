/* M17: real-time priority for a process (POSIX SCHED_FIFO). On QNX this is how cluster_core gets
 * the CPU ahead of everything at a lower priority; on Linux it needs root or an rtprio limit.
 * Returns 0 on success, otherwise prints why and returns -1: the caller keeps running at the
 * normal priority, so a missing permission never stops the cluster. */
#ifndef FC_RT_H
#define FC_RT_H
int rt_set_fifo_priority(const char *who, int prio);
#endif
