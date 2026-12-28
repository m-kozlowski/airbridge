#pragma once

#include <algorithm>
#include <atomic>
#include <stdint.h>

namespace EdfRecorder {

// ESP time of a numeric sample = segment origin + EDF slot time + delay.
// Only the PLD sampler updates the filter, before opening a new burst.
// SAD and BRP need just the current displacement, even while SD is busy.
class SampleClock {
public:
    struct Probe {
        uint32_t ticks, received_ms;
    };

    void start(uint32_t origin) {
        last_rx_ = origin;
        count_ = 0;
        delay_ = 0;
    }

    void observe(Probe probe) {
        if (int32_t(probe.received_ms - last_rx_) <= 0) return;
        last_rx_ = probe.received_ms;
        // The clocks have unrelated epochs. Difference modulo 2^32 also
        // survives an independent wrap of either millis() or STK.
        const uint32_t phase = probe.received_ms - probe.ticks * 10u;
        if (!count_) origin_phase_ = phase;
        phases_[count_ % Window] = int32_t(phase - origin_phase_);
        if (++count_ < Window) return;

        // Suppress late UART replies in both the reference and the live
        // window. Slew by at most 1 ms per new probe, even after an outage.
        int32_t sorted[Window];
        std::copy_n(phases_, Window, sorted);
        std::sort(sorted, sorted + Window);
        const int32_t median = sorted[Window / 2];
        if (count_ == Window) reference_ = median;
        const int32_t current = delay_ms();
        const int32_t target = median - reference_;
        if (target != current) delay_ = current + (target > current ? 1 : -1);
    }

    int32_t delay_ms() const { return delay_.load(std::memory_order_relaxed); }
    unsigned probes() const { return count_; }

private:
    static constexpr unsigned Window = 9;
    uint32_t last_rx_ = 0, origin_phase_ = 0;
    unsigned count_ = 0;
    int32_t phases_[Window]{}, reference_ = 0;
    std::atomic<int32_t> delay_{0};
};

}  // namespace EdfRecorder
