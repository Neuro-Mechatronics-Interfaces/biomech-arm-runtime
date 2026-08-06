#include "windows/hires_clock.hpp"

#include <chrono>
#include <thread>

#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  define NOMINMAX
#  include <windows.h>
// timeBeginPeriod/timeEndPeriod/TIMERR_NOERROR live in the multimedia timer
// header, which WIN32_LEAN_AND_MEAN excludes from <windows.h>; include it
// explicitly. <timeapi.h> is the lean modern header (vs. the older mmsystem.h).
#  include <timeapi.h>
#  pragma comment(lib, "winmm.lib")
#endif

namespace biomech::win {

#if defined(_WIN32)

namespace {
int64_t qpc_frequency() {
    static const int64_t freq = [] {
        LARGE_INTEGER f;
        QueryPerformanceFrequency(&f);
        return static_cast<int64_t>(f.QuadPart);
    }();
    return freq;
}
} // namespace

int64_t now_ns() {
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    const int64_t freq = qpc_frequency();
    // Split to avoid overflow: whole seconds + fractional nanoseconds.
    const int64_t ticks = static_cast<int64_t>(c.QuadPart);
    const int64_t sec = ticks / freq;
    const int64_t rem = ticks % freq;
    return sec * 1'000'000'000LL + (rem * 1'000'000'000LL) / freq;
}

void wait_until(int64_t deadline_ns) {
    constexpr int64_t kSpinMarginNs = 1'000'000; // spin the last ~1 ms
    for (;;) {
        const int64_t remaining = deadline_ns - now_ns();
        if (remaining <= 0) return;
        if (remaining > kSpinMarginNs) {
            // Sleep most of the remaining time; timeBeginPeriod(1) keeps this
            // reasonably accurate. Leave a margin, then spin.
            std::this_thread::sleep_for(std::chrono::nanoseconds(remaining - kSpinMarginNs));
        } else {
            YieldProcessor();
        }
    }
}

ScopedTimerResolution::ScopedTimerResolution() {
    active_ = (timeBeginPeriod(1) == TIMERR_NOERROR);
}
ScopedTimerResolution::~ScopedTimerResolution() {
    if (active_) timeEndPeriod(1);
}

#else // portable fallback

int64_t now_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

void wait_until(int64_t deadline_ns) {
    for (;;) {
        const int64_t remaining = deadline_ns - now_ns();
        if (remaining <= 0) return;
        if (remaining > 1'000'000)
            std::this_thread::sleep_for(std::chrono::nanoseconds(remaining - 1'000'000));
        else
            std::this_thread::yield();
    }
}

ScopedTimerResolution::ScopedTimerResolution() = default;
ScopedTimerResolution::~ScopedTimerResolution() = default;

#endif

} // namespace biomech::win
