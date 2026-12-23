/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - The flight loop's period, from the time stamps of the IMU samples that drive it
 */

#ifndef LOOP_RATE_HPP
#define LOOP_RATE_HPP

#include <cstdint>

namespace abstractx::flight {

// Finds the period once, at the start: the average over the first good run of samples. It does not
// follow later changes, because a filter must not be set up again in flight.
class LoopRate {
public:
    static constexpr uint32_t kSamples = 256;
    static constexpr uint32_t kMinUs = 100, kMaxUs = 10000;

    constexpr void reset() noexcept { *this = LoopRate{}; }

    // Returns true once, when the period is known.
    [[nodiscard]] constexpr bool add(uint64_t timestamp_ns) noexcept {
        if (known_) return false;
        const uint64_t gap = timestamp_ns - last_ns_;
        const bool usable = last_ns_ != 0u && timestamp_ns > last_ns_ && gap <= kMaxUs * 1000ull;
        last_ns_ = timestamp_ns;
        if (!usable) {
            restart(timestamp_ns);
            return false;
        }
        if (gap > longest_ns_) longest_ns_ = gap;
        if (++count_ < kSamples) return false;
        const uint64_t average = (timestamp_ns - first_ns_) / count_;
        if (average < kMinUs * 1000ull || longest_ns_ > average + average * 3u / 4u) {   // a sample was missing
            restart(timestamp_ns);
            return false;
        }
        period_us_ = static_cast<uint32_t>((average + 500u) / 1000u);
        known_ = true;
        return true;
    }

    [[nodiscard]] constexpr bool known() const noexcept { return known_; }
    [[nodiscard]] constexpr uint32_t period_us() const noexcept { return period_us_; }   // 1000 until known

private:
    constexpr void restart(uint64_t now_ns) noexcept {
        first_ns_ = now_ns;
        longest_ns_ = 0u;
        count_ = 0u;
    }

    uint64_t first_ns_{0};
    uint64_t last_ns_{0};
    uint64_t longest_ns_{0};
    uint32_t count_{0};
    uint32_t period_us_{1000};
    bool known_{false};
};

} // namespace abstractx::flight

#endif // LOOP_RATE_HPP
