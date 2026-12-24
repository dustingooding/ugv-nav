#pragma once

#include <ctime>

namespace control {

// CPU time of this thread in milliseconds. It excludes the time when the thread is preempted. Thus it shows the compute
// cost of the code, not the scheduling jitter of the host. The real-time budget limits this quantity. The physical
// deadline also depends on the execution environment (core isolation, scheduling policy).
inline auto thread_cpu_ms() -> double
{
  timespec now{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
  return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
}

}// namespace control
