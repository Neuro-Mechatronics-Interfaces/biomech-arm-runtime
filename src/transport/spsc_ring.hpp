// spsc_ring.hpp -- bounded single-producer/single-consumer ring buffer.
//
// Used for the activation input queue: bio_submit_activation (producer, one
// thread) enqueues owned copies of activation frames; the simulation thread
// (consumer) drains them. Lock-free; when full, push() fails (caller counts the
// drop) rather than blocking the producer or overwriting unread data.
//
// Slot payloads are preallocated to a fixed channel count so steady-state
// enqueue does not allocate.
#ifndef BIOMECH_TRANSPORT_SPSC_RING_HPP
#define BIOMECH_TRANSPORT_SPSC_RING_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace biomech::transport {

// One owned activation record. Arrays are sized to channel_count at construction
// and never reallocated in steady state.
struct ActivationRecord {
    uint64_t sequence = 0;
    int64_t source_time_ns = 0;
    uint32_t channel_count = 0;
    bool has_validity = false;
    std::vector<float> excitation;    // channel_count entries
    std::vector<uint8_t> validity;    // channel_count entries (valid if has_validity)

    void resize(uint32_t channels) {
        excitation.assign(channels, 0.0f);
        validity.assign(channels, 1);
        channel_count = channels;
    }
};

class SpscActivationRing {
public:
    // capacity must be a power of two; usable slots = capacity - 1.
    SpscActivationRing(size_t capacity_pow2, uint32_t channel_count)
        : mask_(capacity_pow2 - 1), slots_(capacity_pow2) {
        for (auto& s : slots_) s.resize(channel_count);
    }

    size_t capacity() const { return mask_; } // usable slots

    // Producer: copy `src` into the next free slot. Returns false if full.
    // `src_excitation` / `src_validity` point to channel_count values;
    // src_validity may be null.
    bool push(uint64_t sequence, int64_t source_time_ns, uint32_t channel_count,
              const float* src_excitation, const uint8_t* src_validity) {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t next = (head + 1) & mask_;
        if (next == tail_.load(std::memory_order_acquire)) return false; // full

        ActivationRecord& r = slots_[head];
        r.sequence = sequence;
        r.source_time_ns = source_time_ns;
        r.channel_count = channel_count;
        r.has_validity = (src_validity != nullptr);
        for (uint32_t i = 0; i < channel_count; ++i) r.excitation[i] = src_excitation[i];
        if (r.has_validity) {
            for (uint32_t i = 0; i < channel_count; ++i) r.validity[i] = src_validity[i];
        }
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Consumer: is there at least one record?
    bool empty() const {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_relaxed);
    }

    // Consumer: number of queued records.
    size_t size() const {
        return (head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed)) & mask_;
    }

    // Consumer: view the oldest record without removing it. Precondition: !empty().
    const ActivationRecord& front() const { return slots_[tail_.load(std::memory_order_relaxed)]; }

    // Consumer: remove the oldest record. Precondition: !empty().
    void pop() {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        tail_.store((tail + 1) & mask_, std::memory_order_release);
    }

    // Consumer helper implementing "read newest available": copy the newest
    // queued record into `out`, discard everything older, and remove all drained
    // records from the ring. Returns true if a record was produced. The count of
    // discarded older records is added to *skipped. Copying into a caller-owned
    // `out` avoids any aliasing with slots the producer may immediately reuse.
    bool pop_latest(ActivationRecord& out, uint64_t* skipped) {
        if (empty()) return false;
        uint64_t drops = 0;
        while (size() > 1) { pop(); ++drops; } // drop stale, keep newest owned
        out = front();                          // copy newest out before freeing
        pop();
        if (skipped) *skipped += drops;
        return true;
    }

private:
    const size_t mask_;
    std::vector<ActivationRecord> slots_;
    // Cache-line separated to avoid false sharing between producer and consumer.
    alignas(64) std::atomic<size_t> head_{0}; // producer writes
    alignas(64) std::atomic<size_t> tail_{0}; // consumer writes
};

} // namespace biomech::transport

#endif // BIOMECH_TRANSPORT_SPSC_RING_HPP
