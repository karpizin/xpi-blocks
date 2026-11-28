// Real-time helpers for the step and edge threads.
#pragma once

#include <cstdint>
#include <string>

namespace xpi_realtime
{

// Switches the calling thread to SCHED_FIFO with `priority` (1-99). Needs CAP_SYS_NICE
// or an rtprio limit (docker: cap_add SYS_NICE). Returns false and sets `error` otherwise;
// the thread then keeps the normal scheduler. priority <= 0 does nothing.
bool make_realtime(int priority, std::string * error);

int64_t monotonic_ns();

// Sleeps until the CLOCK_MONOTONIC time `t_ns`; the last `spin_ns` are busy-waited for
// lower jitter (costs CPU, 0 disables).
void sleep_until_ns(int64_t t_ns, int64_t spin_ns = 0);

// Busy-waits for `ns` nanoseconds (pulse widths of a few microseconds).
void busy_wait_ns(int64_t ns);

}  // namespace xpi_realtime
