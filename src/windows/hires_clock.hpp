// hires_clock.hpp -- monotonic high-resolution wall clock and precise waiting
// for the fixed-rate simulation loop. On Windows this uses QueryPerformance
// Counter plus a raised timer resolution; elsewhere it falls back to
// std::chrono::steady_clock so the rest of the code stays portable for tests.
//
// Real-time note: on Windows this is soft real-time. The loop targets a fixed
// period and measures deadline misses; it does not assume the OS honors the
// requested sleep exactly, which is why wait_until() ends in a short spin.
#ifndef BIOMECH_WINDOWS_HIRES_CLOCK_HPP
#define BIOMECH_WINDOWS_HIRES_CLOCK_HPP

#include <cstdint>

namespace biomech::win {

// Nanoseconds on a monotonic clock. Epoch is arbitrary but stable per process.
int64_t now_ns();

// Busy/sleep hybrid wait until `deadline_ns`. Sleeps coarsely while far away,
// then spins for the final sub-millisecond to hit the deadline accurately.
// Returns immediately if the deadline is already in the past.
void wait_until(int64_t deadline_ns);

// RAII: raise the system timer resolution to ~1 ms for the object's lifetime
// (Windows timeBeginPeriod/timeEndPeriod). No-op on other platforms.
class ScopedTimerResolution {
public:
    ScopedTimerResolution();
    ~ScopedTimerResolution();
    ScopedTimerResolution(const ScopedTimerResolution&) = delete;
    ScopedTimerResolution& operator=(const ScopedTimerResolution&) = delete;

private:
    bool active_ = false;
};

} // namespace biomech::win

#endif // BIOMECH_WINDOWS_HIRES_CLOCK_HPP
