#include "xpi_realtime/realtime.hpp"

#include <cerrno>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <time.h>

namespace xpi_realtime
{

bool make_realtime(int priority, std::string * error)
{
  if (priority <= 0) {
    return true;
  }
  sched_param sp{};
  sp.sched_priority = priority;
  const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  if (rc != 0) {
    if (error) {
      *error = std::strerror(rc);
    }
    return false;
  }
  return true;
}

int64_t monotonic_ns()
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

void sleep_until_ns(int64_t t_ns, int64_t spin_ns)
{
  const int64_t sleep_to = t_ns - spin_ns;
  if (sleep_to > monotonic_ns()) {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(sleep_to / 1000000000LL);
    ts.tv_nsec = static_cast<long>(sleep_to % 1000000000LL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
    }
  }
  while (monotonic_ns() < t_ns) {
  }
}

void busy_wait_ns(int64_t ns)
{
  const int64_t end = monotonic_ns() + ns;
  while (monotonic_ns() < end) {
  }
}

}  // namespace xpi_realtime
