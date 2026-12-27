// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-09] docs/SPECIFICATION.md
// Notches that follow vibration, Betaflight's method. Why it and not INAV's: docs/GYRO_FILTERS.md. No Betaflight headers here.
// @from betaflight common/filter.c: svfNotchInit, svfNotchUpdate, svfNotchApply, pt1FilterGain | same [SPEC-IR-09]: a notch that stays exact while its frequency moves; the sine comes from the C library, Betaflight's is an approximation
// @from betaflight common/sdft.c: sdftInit, sdftPushBatch, sdftWinSq, updateEdges | same [SPEC-IR-09]: spectrum updated with every sample
// @from betaflight flight/dyn_notch_filter.c: dynNotchInit, resetState, dynNotchPush, dynNotchUpdate, dynNotchProcess, dynNotchFilter | same [SPEC-IR-09]: ignores peaks that are only noise, finds the frequency between two steps, moves fast to strong peaks
// @from betaflight flight/dyn_notch_filter.c: getMaxFFT, resetMaxFFT, isDynNotchActive, dynNotchUpdateRateSupported | dropped [SPEC-IR-09]: for the on-screen display, and for loops slower than 2 kHz
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>

namespace gyro {

struct ExactSine { static void sincos(float x, float& s, float& c) { s = std::sin(x); c = std::cos(x); } };

template <class Sine = ExactSine>
class SteadyNotches {
public:
    static constexpr int kCount = 3;                         // per axis
    struct Settings { uint32_t looptime_us; float min_hz, max_hz, q; };

    void init(const Settings& s) {
        *this = {};
        dt_ = s.looptime_us * 1e-6f;
        const float loop_hz = 1e6f / s.looptime_us;
        q_ = s.q;
        min_ = s.min_hz;
        max_ = std::min(std::max(s.min_hz, s.max_hz), loop_hz / 2);
        average_ = std::max(1, int(1000000u / (2u * s.looptime_us * uint32_t(std::max(s.min_hz, s.max_hz)))));
        resolution_ = loop_hz / average_ / kWindow;
        first_ = std::max(1, int(std::lrint(min_ / resolution_)));
        last_ = std::min(kBins - 1, int(std::lrint(max_ / resolution_)));
        floor_first_ = std::max(first_, int(std::lrint(kFloorMinHz / resolution_)));
        if (floor_first_ > last_ - 3) floor_first_ = first_;
        const float step = 2 * std::numbers::pi_v<float> / kWindow;
        for (int i = 0; i < kBins; ++i) { float s, c; Sine::sincos(step * i, s, c); turn_[i] = {kDamping * c, kDamping * s}; }
        oldest_weight_ = std::pow(kDamping, float(kWindow));
        for (auto& a : axes_)
            for (int p = 0; p < kCount; ++p) {
                a.center[p] = (p + 0.5f) * (max_ - min_) / kCount + min_;
                a.notch[p].tune(a.center[p], dt_, q_);
            }
    }
    // One sample of each axis: filters it, then does a quarter of the search for one axis.
    void run(std::span<float, 3> rate) {
        for (int i = 0; i < 3; ++i) {
            axes_[i].sum += rate[i];
            for (auto& n : axes_[i].notch) rate[i] = n(rate[i]);
        }
        if (collected_ == average_) {
            collected_ = 0;
            for (auto& a : axes_) a.mean = std::exchange(a.sum, 0.0f) * (1.0f / float(average_));
            steps_left_ = 3 * 4;
        }
        for (auto& a : axes_) add_to_spectrum(a);
        ++collected_;
        if (steps_left_ > 0) { --steps_left_; search(); }
    }
    float center_hz(int axis, int notch) const { return axes_[axis].center[notch]; }

private:
    static constexpr int kWindow = 72, kBins = kWindow / 2;
    static constexpr float kDamping = 0.9999f, kFloorMinHz = 60, kSmoothHz = 4;
    struct Complex { float re = 0, im = 0; };
    struct Peak { int bin = 0; float power = 0; };

    class Notch {                                            // state variable filter
    public:
        void tune(float hz, float dt, float q) {
            float s, c;
            Sine::sincos(std::numbers::pi_v<float> * hz * dt, s, c);
            const float f = s / c, k = 1 / q, d = 1 / (1 + f * (f + k));
            a1_ = d;  a2_ = f * d * k;  fq_ = f * q;
        }
        float operator()(float in) {
            const float band = a1_ * s1_ + a2_ * (in - s2_), low = s2_ + fq_ * band;
            s1_ = 2 * band - s1_;
            s2_ = 2 * low - s2_;
            return in - band;
        }
    private:
        float a1_ = 0, a2_ = 0, fq_ = 0, s1_ = 0, s2_ = 0;
    };
    struct Axis {
        std::array<float, kWindow> sample{};
        std::array<Complex, kBins> spectrum{};
        std::array<Notch, kCount> notch{};
        std::array<float, kCount> center{};
        float sum = 0, mean = 0;
        int write = 0;
    };

    // Exchanges the oldest sample for the newest one in the spectrum, spread over the samples that are averaged.
    void add_to_spectrum(Axis& a) {
        const int part = (last_ - first_ + 1) / average_, from = first_ + part * collected_;
        const bool final = collected_ == average_ - 1;
        const float change = a.mean - oldest_weight_ * a.sample[a.write];
        if (final) { a.sample[a.write] = a.mean; a.write = (a.write + 1) % kWindow; }
        const int begin = collected_ == 0 ? from - 1 : from; // one bin more at both ends, for the window
        const int end = final ? std::min(last_ + 1, kBins - 1) : from + part - 1;
        for (int i = begin; i <= end; ++i) {
            const Complex x{a.spectrum[i].re + change, a.spectrum[i].im}, w = turn_[i];
            a.spectrum[i] = {w.re * x.re - w.im * x.im, w.re * x.im + w.im * x.re};
        }
    }
    void search() {
        Axis& a = axes_[axis_];
        switch (std::exchange(step_, (step_ + 1) % 4)) {
        case 0: power_spectrum(a); break;
        case 1: find_peaks(); break;
        case 2: move_centers(a); break;
        case 3:
            for (int p = 0; p < kCount; ++p) if (above_noise(p)) a.notch[p].tune(a.center[p], dt_, q_);
            axis_ = (axis_ + 1) % 3;
        }
    }
    void power_spectrum(const Axis& a) {                     // with a Hann window, done on the spectrum
        noise_ = 0;
        for (int i = first_; i <= last_; ++i) {
            const Complex c = a.spectrum[i], l = a.spectrum[i - 1], r = i + 1 < kBins ? a.spectrum[i + 1] : Complex{};
            const bool edge = i == kBins - 1;                // highest bin: no right neighbour
            const float re = edge ? c.re - l.re : c.re - 0.5f * (l.re + r.re), im = edge ? c.im - l.im : c.im - 0.5f * (l.im + r.im);
            power_[i] = re * re + im * im;
            if (i >= floor_first_) noise_ += power_[i];
        }
    }
    void find_peaks() {                                      // the strongest three, then in order of frequency
        peaks_ = {};
        for (int bin = first_ + 1; bin < last_; ++bin) {
            const float v = power_[bin];
            if (!(v > power_[bin - 1] && v > power_[bin + 1])) continue;
            const auto lower = std::find_if(peaks_.begin(), peaks_.end(), [v](const Peak& p) { return v > p.power; });
            if (lower != peaks_.end()) { std::move_backward(lower, peaks_.end() - 1, peaks_.end()); *lower = {bin, v}; }
            ++bin;                                           // the next one can not be a peak
        }
        std::sort(peaks_.begin(), peaks_.end(), [](const Peak& a, const Peak& b) { return a.bin && (!b.bin || a.bin < b.bin); });
    }
    bool above_noise(int p) const { return peaks_[p].bin != 0 && peaks_[p].power > noise_; }
    void move_centers(Axis& a) {
        int counted = 0;                                     // the noise is what is left without the peaks
        for (const Peak& p : peaks_) if (p.bin > floor_first_) {
            noise_ -= 0.75f * power_[p.bin - 1];
            noise_ -= power_[p.bin];
            noise_ -= 0.75f * power_[p.bin + 1];
            ++counted;
        }
        noise_ = noise_ / float(last_ - floor_first_ - counted + 1) * 2;
        for (int p = 0; p < kCount; ++p) if (above_noise(p)) {
            const int bin = peaks_[p].bin;
            const float left = power_[bin - 1], right = power_[bin + 1], bend = 2 * (left - 2 * power_[bin] + right);
            const float at = float(bin) + (bend != 0 ? (left - right) / bend : 0.0f);
            const float hz = std::clamp(at * resolution_, min_, max_);
            const float speed = kSmoothHz * std::clamp(peaks_[p].power / noise_, 1.0f, 10.0f);
            const float omega = 2 * std::numbers::pi_v<float> * speed * (3 * 4 * dt_);
            a.center[p] += omega / (omega + 1) * (hz - a.center[p]);
        }
    }

    std::array<Axis, 3> axes_{};
    std::array<Complex, kBins> turn_{};
    std::array<float, kBins> power_{};
    std::array<Peak, kCount> peaks_{};
    float dt_ = 0, q_ = 1, min_ = 0, max_ = 0, resolution_ = 1, oldest_weight_ = 0, noise_ = 0;
    int average_ = 1, first_ = 1, last_ = 1, floor_first_ = 1, collected_ = 0, steps_left_ = 0, step_ = 0, axis_ = 0;
};
}  // namespace gyro
