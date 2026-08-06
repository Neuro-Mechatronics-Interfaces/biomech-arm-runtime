// test_transport -- standalone correctness tests for the lock-free transport
// primitives. No MuJoCo dependency, so this runs in CI even before MuJoCo is
// vendored. Returns nonzero on first failure.
#include "transport/mailbox.hpp"
#include "transport/spsc_ring.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

using biomech::transport::ActivationRecord;
using biomech::transport::Mailbox;
using biomech::transport::SpscActivationRing;

namespace {
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}
} // namespace

// A trivially copyable snapshot stand-in for the mailbox test.
struct Snap {
    uint64_t seq = 0;
    double value = 0.0;
};

static void test_ring_basic() {
    SpscActivationRing ring(8, /*channels=*/3);
    check(ring.empty(), "ring starts empty");

    float e[3] = {0.1f, 0.2f, 0.3f};
    check(ring.push(1, 100, 3, e, nullptr), "push 1");
    check(!ring.empty(), "not empty after push");
    check(ring.size() == 1, "size 1");

    ActivationRecord out;
    out.resize(3);
    uint64_t skipped = 0;
    check(ring.pop_latest(out, &skipped), "pop_latest returns record");
    check(out.sequence == 1, "sequence preserved");
    // Compare against the source lvalue (not a literal) so the check is exact on
    // SSE targets and still robust on x87 (excess-precision) toolchains.
    check(out.excitation[1] == e[1], "excitation preserved");
    check(skipped == 0, "no skips for single record");
    check(ring.empty(), "empty after draining");
}

static void test_ring_drops_stale() {
    SpscActivationRing ring(8, 2);
    float e[2] = {0.f, 0.f};
    for (uint64_t s = 1; s <= 5; ++s) {
        e[0] = static_cast<float>(s);
        check(ring.push(s, static_cast<int64_t>(s), 2, e, nullptr), "push many");
    }
    ActivationRecord out;
    out.resize(2);
    uint64_t skipped = 0;
    check(ring.pop_latest(out, &skipped), "pop_latest of many");
    check(out.sequence == 5, "keeps newest");
    check(skipped == 4, "counts 4 older as skipped");
    check(ring.empty(), "fully drained");
}

static void test_ring_full() {
    SpscActivationRing ring(4, 1); // usable slots = 3
    float e[1] = {0.f};
    check(ring.push(1, 1, 1, e, nullptr), "push a");
    check(ring.push(2, 2, 1, e, nullptr), "push b");
    check(ring.push(3, 3, 1, e, nullptr), "push c");
    check(!ring.push(4, 4, 1, e, nullptr), "fourth push fails (full)");
}

static void test_mailbox_latest() {
    Mailbox<Snap> mb;
    check(!mb.acquire(), "no value initially");

    mb.producer_slot() = Snap{1, 1.0};
    mb.publish();
    mb.producer_slot() = Snap{2, 2.0};
    mb.publish(); // overwrites unread -> latest wins

    check(mb.acquire(), "acquire sees a value");
    check(mb.consumer_slot().seq == 2, "latest value wins");
    check(!mb.acquire(), "nothing new after consuming");
}

// Concurrent stress: producer publishes a monotonically increasing sequence;
// consumer must only ever observe non-decreasing, valid sequences (never a torn
// or stale-then-newer inversion within a single acquired value).
static void test_mailbox_concurrent() {
    Mailbox<Snap> mb;
    std::atomic<bool> stop{false};
    constexpr uint64_t N = 200000;

    std::thread producer([&] {
        for (uint64_t i = 1; i <= N; ++i) {
            mb.producer_slot() = Snap{i, static_cast<double>(i)};
            mb.publish();
        }
        stop.store(true);
    });

    uint64_t last = 0;
    bool inversion = false;
    bool torn = false;
    while (!stop.load() || mb.has_fresh()) {
        if (mb.acquire()) {
            const Snap s = mb.consumer_slot();
            if (s.seq < last) inversion = true;             // must be non-decreasing
            if (s.value != static_cast<double>(s.seq)) torn = true; // fields consistent
            last = s.seq;
        }
    }
    producer.join();

    check(!inversion, "consumer never sees a sequence go backwards");
    check(!torn, "consumer never sees a torn (mismatched) snapshot");
    check(last <= N, "final sequence within range");
}

int main() {
    test_ring_basic();
    test_ring_drops_stale();
    test_ring_full();
    test_mailbox_latest();
    test_mailbox_concurrent();

    if (g_failures == 0) {
        std::printf("all transport tests passed\n");
        return 0;
    }
    std::fprintf(stderr, "%d transport test(s) failed\n", g_failures);
    return 1;
}
