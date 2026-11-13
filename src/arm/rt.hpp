// rt.hpp - the few operating-system calls a real-time loop needs: read the
// clock, sleep until an exact moment, set a thread's priority, keep memory
// from being paged out. Plain POSIX, so it builds on QNX and on Linux; the
// one QNX-only call (ClockPeriod) is marked.
#pragma once

#include <cstdint>

namespace rt {

// Nanoseconds from a clock that never jumps (CLOCK_MONOTONIC).
int64_t now_ns();

// Sleep until the clock reaches t_ns (an absolute time). A loop that does
//   next += period; sleep_until(next);
// keeps an exact rhythm: a late wake-up does not push later cycles back.
void sleep_until(int64_t t_ns);

// Sleep for at least ns (a relative sleep). A loop that does
//   work(); sleep_for(period);
// drifts: every cycle is period + work time + wake-up delay.
void sleep_for(int64_t ns);

// Give the calling thread a scheduling policy and priority.
//   realtime = true:  SCHED_FIFO - runs until it blocks; any lower-priority
//                     thread is pre-empted the moment this one is ready.
//   realtime = false: the ordinary policy that normal programs get (on QNX,
//                     round-robin with the other threads at the same priority).
// Returns false (and prints why) if the system refuses, e.g. not root on Linux.
bool set_priority(bool realtime, int priority, const char *who);

// Lock all of the process's memory into RAM, now and in the future, so the
// loop never waits for a page to be brought in.
bool lock_memory();

// Keep the calling thread on one CPU (QNX: ThreadCtl run mask; Linux: affinity).
bool pin_to_cpu(int cpu, const char *who);

// QNX only: the kernel's timer tick in microseconds (0 elsewhere). Relative
// sleeps are rounded up to whole ticks, plus one tick so they are never short.
long clock_tick_us();

}  // namespace rt
