#pragma once
#include <pthread.h>

#include <cstdint>
#include <string>
namespace kinova {
struct RtConfig {
  int priority = 80;
  int cpu = -1;
  bool lock_memory = true;
  bool pin_cpu_latency = true;
};
struct RtReport {
  bool mlock_ok = false;
  bool cpu_latency_pinned = false;
  int policy = -1;
  int priority = -1;
  int cpu = -1;
  std::string note;
};
RtReport enable_rt(const RtConfig&);  // best-effort; never throws
// Moves an already-running thread (e.g. one a vendor SDK started) to SCHED_FIFO `priority` and,
// if that took, pins it to `cpu` (-1 = leave unpinned). Pinning a normal thread onto the RT loop's
// core would starve it. Best effort, never throws; returns "" on success, else what failed.
std::string raise_thread(pthread_t thread, int priority, int cpu);
// For a raised thread that stays on the shared cores (the Supervisor's sampler): first takes
// `avoid_cpu` (the RT loop's core; -1 = none) out of the thread's affinity, then sets
// SCHED_FIFO `priority` with SCHED_RESET_ON_FORK, so a thread it creates (say, from inside a
// backend callback) starts as a normal thread instead of inheriting FIFO. Refuses, leaving the
// thread untouched, if `avoid_cpu` is the only core it may run on. Best effort, never throws;
// returns "" on success, else what failed.
std::string raise_shared_thread(pthread_t thread, int priority, int avoid_cpu);
struct ResourceUsage {
  uint64_t minflt = 0, majflt = 0, nvcsw = 0, nivcsw = 0;
};
ResourceUsage read_usage();  // getrusage(RUSAGE_THREAD)
std::string introspect();    // applied sched + affinity + usage, human-readable
}  // namespace kinova
