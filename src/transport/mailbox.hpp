// mailbox.hpp -- lock-free single-producer/single-consumer latest-value mailbox
// (triple buffer). The producer (simulation thread) always has a slot to write
// without blocking; the consumer (render/poll thread) always sees the most
// recently published complete value. Old values are dropped, never queued.
//
// Correctness: the three slot indices (write/back/read) are stored as a single
// packed atomic word and are always a permutation of {0,1,2}. Both publish()
// and acquire() perform a full-word CAS, so the permutation invariant holds
// under concurrent access; producer swaps write<->back, consumer swaps
// back<->read. The producer never touches `read`, the consumer never touches
// `write`, so their slots never alias.
#ifndef BIOMECH_TRANSPORT_MAILBOX_HPP
#define BIOMECH_TRANSPORT_MAILBOX_HPP

#include <array>
#include <atomic>
#include <cstdint>

namespace biomech::transport {

template <class T>
class Mailbox {
public:
    Mailbox() : state_(pack(/*write*/ 0, /*back*/ 1, /*read*/ 2, /*dirty*/ 0)) {}

    Mailbox(const Mailbox&) = delete;
    Mailbox& operator=(const Mailbox&) = delete;

    // ---- Producer side (one thread) ------------------------------------
    // Slot the producer may fill in place before calling publish().
    T& producer_slot() { return slots_[idx_write(state_.load(std::memory_order_relaxed))]; }

    // Publish the value currently in producer_slot() as the latest. After this
    // returns, producer_slot() refers to a different, reusable slot.
    void publish() {
        uint32_t cur = state_.load(std::memory_order_relaxed);
        uint32_t next;
        do {
            const uint32_t w = idx_write(cur);
            const uint32_t b = idx_back(cur);
            const uint32_t r = idx_read(cur);
            next = pack(b, w, r, /*dirty*/ 1); // swap write<->back, mark fresh
        } while (!state_.compare_exchange_weak(
            cur, next, std::memory_order_release, std::memory_order_relaxed));
    }

    // ---- Consumer side (one thread) ------------------------------------
    // If a value has been published since the last successful acquire(), makes
    // it visible via consumer_slot() and returns true. Otherwise returns false
    // and consumer_slot() is unchanged (still the previous value, if any).
    bool acquire() {
        uint32_t cur = state_.load(std::memory_order_acquire);
        uint32_t next;
        do {
            if (!dirty(cur)) return false;
            const uint32_t w = idx_write(cur);
            const uint32_t b = idx_back(cur);
            const uint32_t r = idx_read(cur);
            next = pack(w, r, b, /*dirty*/ 0); // swap back<->read, clear fresh
        } while (!state_.compare_exchange_weak(
            cur, next, std::memory_order_acquire, std::memory_order_relaxed));
        return true;
    }

    // Latest acquired value. Valid after any successful acquire(); stable until
    // the next acquire() call.
    const T& consumer_slot() const { return slots_[idx_read(state_.load(std::memory_order_relaxed))]; }

    // Has any value ever been published and not yet consumed?
    bool has_fresh() const { return dirty(state_.load(std::memory_order_acquire)); }

    // One-time initialization helper: apply `fn` to every underlying slot BEFORE
    // any concurrent use (e.g. to size the snapshot vectors). Not thread-safe;
    // call only during single-threaded setup.
    static constexpr size_t slot_count = 3;
    template <class Fn>
    void init_slots(Fn&& fn) {
        for (auto& s : slots_) fn(s);
    }

private:
    static constexpr uint32_t pack(uint32_t w, uint32_t b, uint32_t r, uint32_t d) {
        return (w & 3u) | ((b & 3u) << 2) | ((r & 3u) << 4) | ((d & 1u) << 6);
    }
    static constexpr uint32_t idx_write(uint32_t s) { return s & 3u; }
    static constexpr uint32_t idx_back(uint32_t s) { return (s >> 2) & 3u; }
    static constexpr uint32_t idx_read(uint32_t s) { return (s >> 4) & 3u; }
    static constexpr bool dirty(uint32_t s) { return ((s >> 6) & 1u) != 0; }

    std::array<T, 3> slots_{};
    std::atomic<uint32_t> state_;
};

} // namespace biomech::transport

#endif // BIOMECH_TRANSPORT_MAILBOX_HPP
