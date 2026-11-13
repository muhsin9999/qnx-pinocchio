// rt.cpp - see rt.hpp.
#include "rt.hpp"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#ifdef __QNX__
#include <sys/neutrino.h>
#endif

namespace rt {

int64_t now_ns()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

static timespec to_timespec(int64_t ns)
{
    timespec ts;
    ts.tv_sec = ns / 1000000000;
    ts.tv_nsec = ns % 1000000000;
    return ts;
}

void sleep_until(int64_t t_ns)
{
    timespec ts = to_timespec(t_ns);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {}
}

void sleep_for(int64_t ns)
{
    timespec ts = to_timespec(ns), rest;
    while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &rest) == EINTR) ts = rest;
}

bool set_priority(bool realtime, int priority, const char *who)
{
    sched_param sp{};
    int policy = realtime ? SCHED_FIFO : SCHED_OTHER;
#ifdef __QNX__
    sp.sched_priority = priority;  // QNX gives ordinary threads a priority too (10 by default)
#else
    sp.sched_priority = realtime ? priority : 0;  // Linux: SCHED_OTHER has no priority
#endif
    int err = pthread_setschedparam(pthread_self(), policy, &sp);
    if (err) {
        std::fprintf(stderr, "%s: cannot set %s priority %d: %s\n", who,
                     realtime ? "SCHED_FIFO" : "ordinary", priority, std::strerror(err));
        return false;
    }
    return true;
}

bool lock_memory()
{
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        std::perror("mlockall");
        return false;
    }
    return true;
}

bool pin_to_cpu(int cpu, const char *who)
{
#ifdef __QNX__
    if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)(1u << cpu)) == -1) {
#else
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof set, &set) != 0) {
#endif
        std::fprintf(stderr, "%s: cannot pin to CPU %d\n", who, cpu);
        return false;
    }
    return true;
}

long clock_tick_us()
{
#ifdef __QNX__
    struct _clockperiod now{};
    if (ClockPeriod(CLOCK_REALTIME, nullptr, &now, 0) == -1) return 0;
    return now.nsec / 1000;
#else
    return 0;
#endif
}

}  // namespace rt
