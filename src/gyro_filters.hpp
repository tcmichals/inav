// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-07] [SPEC-IR-10] docs/SPECIFICATION.md
// The gyro filters between the averaged gyro and the control loop, in C++. First C++ part of INAV ([SPEC-FLIGHT-18], [SPEC-IR-07]).
// This version computes exactly what INAV computes, including two oddities marked INAV below. No INAV headers here.
// @from inav common/filter.c: pt1FilterInit, pt1FilterApply, pt1FilterUpdateCutoff | same [SPEC-IR-07]: main low pass
// @from inav common/filter.c: biquadFilterInit, biquadFilterUpdate, biquadFilterApplyDF1 | same [SPEC-IR-07]: notch filters; only the notch type is used here
// @from inav common/lulu.c: luluFilterInit, luluFilterApply, luluFilterPartialApply, fixRoad | same [SPEC-IR-07]: removes single spikes; off by default
// @from inav flight/gyroanalyse.c: gyroDataAnalyseStateInit, gyroDataAnalysePush, gyroDataAnalyse, gyroDataAnalyseUpdate, computeParabolaMean | same [SPEC-IR-07]: finds the vibration frequencies; our own FFT, because INAV's is for ARM microcontrollers
// @from inav flight/dynamic_gyro_notch.c: dynamicGyroNotchFiltersInit, dynamicGyroNotchFiltersUpdate, dynamicGyroNotchFiltersApply | same [SPEC-IR-07]: notches that follow the vibration
// @from inav flight/secondary_dynamic_gyro_notch.c: secondaryDynamicGyroNotchFiltersInit, secondaryDynamicGyroNotchFiltersUpdate, secondaryDynamicGyroNotchFiltersApply | same [SPEC-IR-07]: second pass on the strongest frequency, "3D" mode
// @from inav sensors/gyro.c: gyroFilter, gyroInitFilters, gyroUpdateDynamicLpf | different [SPEC-IR-07]: same calculation; no DEBUG_LULU output; the first low pass (gyro_anti_aliasing_lpf_hz) stays in INAV
#pragma once
#include "steady_notch.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <utility>

extern "C" {
float sin_approx(float x);                                   // INAV common/maths.c
float cos_approx(float x);
}

namespace gyro {
inline constexpr float kPi = 3.14159265358979323846f;

enum class NotchMethod : uint8_t { Inav, Betaflight };

struct Settings {
    uint32_t looptime_us;
    uint16_t main_lpf_hz;            // 0: off
    uint8_t  lulu_samples;           // 0: off
    bool     notch;                  // follows vibration, 3 notches per axis
    bool     second_notch;           // "3D" mode
    uint16_t notch_q, second_notch_q;  // 100 = 1.0
    uint16_t notch_min_hz;
    NotchMethod method = NotchMethod::Inav;
    bool     fine_peaks = false;     // true: frequency between two FFT steps, as INAV intended (docs/INAV_ISSUES.md 2)
    uint16_t kalman_q = 0;           // 0: off; INAV's default is 100
};

// The notches we fly with (docs/GYRO_FILTERS.md). The upper limit sets how fine the spectrum is: 13.9 Hz for each step
// at 2 kHz. A peak needs a neighbour on both sides, so the lowest vibration that is found lies two steps above the lower limit's.
inline constexpr float kSteadyMaxHz = 500;
inline Settings with_steady_notch(Settings s) {
    s.method = NotchMethod::Betaflight;
    s.notch_min_hz = 30;
    s.notch_q = 260;
    return s;
}

class LowPass {                      // first order
public:
    void init(float cutoff_hz, float dt) { *this = {}; dt_ = dt; set_cutoff(cutoff_hz); }
    void set_cutoff(float hz) { const float rc = 1.0f / (2.0f * kPi * hz); alpha_ = dt_ / (rc + dt_); }
    float operator()(float in) { return state_ = state_ + alpha_ * (in - state_); }
private:
    float state_ = 0, alpha_ = 0, dt_ = 0;
};

class Notch {
public:
    // Changing the frequency keeps the filter's memory, so it can be done in flight. INAV: the frequency is cut to whole Hz.
    void tune(uint16_t hz, uint32_t looptime_us, float q) {
        if (hz >= 1000000u / looptime_us / 2u) { b0_ = 1; b1_ = b2_ = a1_ = a2_ = 0; return; }
        const float rate = 1.0f / (float(looptime_us) * 0.000001f);
        const float omega = 2.0f * kPi * float(hz) / rate;
        const float sn = sin_approx(omega), cs = cos_approx(omega);
        const float alpha = sn / (2 * q), a0 = 1 + alpha;
        b0_ = 1 / a0;  b1_ = -2 * cs / a0;  b2_ = 1 / a0;
        a1_ = -2 * cs / a0;  a2_ = (1 - alpha) / a0;
    }
    float operator()(float in) {
        const float out = b0_ * in + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = std::exchange(x1_, in);
        y2_ = std::exchange(y1_, out);
        return out;
    }
private:
    float b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0;
    float x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0;
};

class Lulu {                         // takes out spikes shorter than N samples
public:
    void init(int samples) { *this = {}; n_ = std::clamp(samples, 1, kMaxN); size_ = 2 * n_ + 1; }
    float operator()(float in) {
        const int at = next_;
        next_ = (next_ + 1) % size_;
        up_[at] = in;
        down_[at] = -in;
        for (int n = 1; n <= n_; ++n) {
            const int before = (at + size_ - 2 * n) % size_;
            for (auto* s : {&up_, &down_}) { cut_peaks(*s, before, n); fill_dips(*s, before, n); }
        }
        const int out = (at + size_ - n_) % size_;
        return (up_[out] - down_[out]) / 2;
    }
private:
    static constexpr int kMaxN = 15;
    using Ring = std::array<float, 2 * kMaxN + 1>;
    template <class Fix> void walk(Ring& s, int before, int n, Fix fix) const {
        float prev = s[before];
        for (int i = 0; i < n; ++i) {
            float& here = s[(before + 1 + i) % size_];
            const float cur = here;
            fix(prev, here, s[(before + 1 + n + i) % size_]);
            prev = cur;
        }
    }
    void cut_peaks(Ring& s, int before, int n) const {
        walk(s, before, n, [](float p, float& c, float x) { if (p < c && c > x) c = std::max(p, x); });
    }
    void fill_dips(Ring& s, int before, int n) const {
        walk(s, before, n, [](float p, float& c, float x) { if (p > c && c < x) c = std::min(p, x); });
    }
    Ring up_{}, down_{};
    int n_ = 1, size_ = 3, next_ = 0;
};

// Strength of 32 frequencies in 64 samples. Bin 0 also holds the highest frequency, as in INAV's library.
class Fft64 {
public:
    static constexpr int kSize = 64, kBins = kSize / 2;
    void init() {
        for (int i = 0; i < kBins; ++i) { cos_[i] = std::cos(2 * kPi * i / kSize); sin_[i] = std::sin(2 * kPi * i / kSize); }
    }
    void transform(std::array<float, kSize>& data) {
        for (int i = 0; i < kSize; ++i) {
            int r = 0;
            for (int b = 0; b < 6; ++b) r |= ((i >> b) & 1) << (5 - b);
            re_[r] = data[i];
            im_[r] = 0;
        }
        for (int half = 1; half < kSize; half *= 2)
            for (int start = 0; start < kSize; start += 2 * half)
                for (int k = 0; k < half; ++k) {
                    const int a = start + k, b = a + half, w = k * (kBins / half);
                    const float x = re_[b] * cos_[w] + im_[b] * sin_[w], y = im_[b] * cos_[w] - re_[b] * sin_[w];
                    re_[b] = re_[a] - x;  im_[b] = im_[a] - y;
                    re_[a] += x;          im_[a] += y;
                }
    }
    void magnitude(std::array<float, kSize>& out) const {
        out[0] = std::sqrt(re_[0] * re_[0] + re_[kBins] * re_[kBins]);
        for (int i = 1; i < kBins; ++i) out[i] = std::sqrt(re_[i] * re_[i] + im_[i] * im_[i]);
    }
private:
    std::array<float, kBins> cos_{}, sin_{};
    std::array<float, kSize> re_{}, im_{};
};

// Finds the three strongest vibration frequencies of one axis after the other. One quarter of the work per sample.
template <class Fft>
class VibrationFinder {
public:
    static constexpr int kPeaks = 3;
    using Frequencies = std::array<float, kPeaks>;           // Hz, 0: no peak

    void init(uint16_t min_hz, uint32_t looptime_us, bool fine) {
        *this = {};
        fine_ = fine;
        const auto rate = uint16_t(1e6f / looptime_us / kDecimate);
        const auto top = uint16_t(rate / 2);
        resolution_ = float(top) / kBins;
        first_bin_ = uint8_t(min_hz / std::lrint(resolution_));
        for (int i = 0; i < kWindow; ++i) window_[i] = 0.5f - 0.5f * cos_approx(2 * kPi * i / (kWindow - 1));
        fft_.init();
        for (auto& axis : smooth_) for (auto& f : axis) f.init(25, (looptime_us * 4 * 3) * 1e-6f);
    }
    // Takes one filtered sample per axis. Returns the axis that has new frequencies, or -1.
    int add(std::span<const float, 3> sample) {
        if (decimate_ == 0) {
            for (int a = 0; a < 3; ++a) history_[a][write_] = sample[a];
            write_ = (write_ + 1) % kWindow;
        }
        decimate_ = (decimate_ + 1) % kDecimate;
        const int step = std::exchange(step_, (step_ + 1) % 4);
        if (step == 0) fft_.transform(data_);
        if (step == 2) { fft_.magnitude(data_); find_peaks(); }
        return step == 3 ? finish_axis() : -1;
    }
    const Frequencies& frequencies() const { return found_; }

private:
    static constexpr int kWindow = 64, kBins = kWindow / 2, kDecimate = 2;
    struct Peak { int bin = 0; float height = 0; };

    void find_peaks() {
        peaks_ = {};
        for (int bin = first_bin_ + 1; bin < kBins - 1; ++bin) {
            const float h = data_[bin];
            if (!(h > data_[bin - 1] && h > data_[bin + 1])) continue;
            const auto lower = std::find_if(peaks_.begin(), peaks_.end(), [h](const Peak& p) { return h > p.height; });
            if (lower != peaks_.end()) {
                std::move_backward(lower, peaks_.end() - 1, peaks_.end());
                *lower = {bin, h};
            }
            ++bin;                                           // the next one can not be a peak
        }
        std::sort(peaks_.begin(), peaks_.end(), [](const Peak& a, const Peak& b) { return a.bin && (!b.bin || a.bin < b.bin); });
    }
    float between_bins(int bin) const {                      // top of the parabola through three neighbours
        const float left = data_[bin - 1], right = data_[bin + 1], bend = 2 * (left - 2 * data_[bin] + right);
        return bend != 0 ? std::clamp((left - right) / bend, -0.5f, 0.5f) : 0.0f;
    }
    int finish_axis() {
        const int axis = axis_;
        for (int i = 0; i < kPeaks; ++i) {
            const int bin = std::clamp(peaks_[i].bin, int(first_bin_), kBins - 1);
            // INAV: the correction between two bins is always 0, because it reads the left neighbour twice (gyroanalyse.c, y2).
            found_[i] = peaks_[i].bin > 0 ? smooth_[axis][i]((float(bin) + (fine_ ? between_bins(bin) : 0.0f)) * resolution_) : 0.0f;
        }
        axis_ = (axis_ + 1) % 3;
        for (int i = 0; i < kWindow; ++i) data_[i] = history_[axis_][i] * window_[i];
        return axis;
    }

    std::array<std::array<float, kWindow>, 3> history_{};
    std::array<float, kWindow> window_{}, data_{};
    Fft fft_;
    bool fine_ = false;
    std::array<std::array<LowPass, kPeaks>, 3> smooth_{};
    std::array<Peak, kPeaks> peaks_{};
    Frequencies found_{};
    float resolution_ = 0;
    int write_ = 0, step_ = 0, axis_ = 0, decimate_ = 0;
    uint8_t first_bin_ = 0;
};

// Follows the wanted rate closely and smooths more when the gyro is noisy (INAV's "setpoint Kalman filter").
// @from inav flight/kalman.c: gyroKalmanInitAxis, kalman_process, updateAxisVariance | different [SPEC-IR-10]: same numbers, but it can not get stuck on "not a number"
class RateKalman {
public:
    void init(uint16_t q) { *this = {}; q_ = q * 0.03f; }
    void wanted(float rate) { wanted_ = rate; }
    float operator()(float in) {
        const float noise = std::sqrt(std::max(variance(in), 0.0f)) * 0.67f;     // rounding can put the variance below 0
        x_ += x_ - last_;
        last_ = x_;
        if (last_ != 0.0f) error_ = std::fabs(1.0f - wanted_ / last_);
        p_ += q_ * error_;
        const float gain = p_ / (p_ + noise);
        if (!std::isfinite(gain)) { x_ = last_ = in; p_ = 30; return in; }       // INAV stays broken here: start again from the gyro
        x_ += gain * (in - x_);
        p_ *= 1.0f - gain;
        return x_;
    }

private:
    static constexpr int kWindow = 64;
    float variance(float in) {
        const float d = (in - mean_) * (in - mean_);
        rates_[at_] = in; sum_ += in;
        squares_[at_] = d; sum_squares_ += d;
        if (++at_ > kWindow) at_ = 0;
        sum_ -= rates_[at_];
        sum_squares_ -= squares_[at_];
        mean_ = sum_ / kWindow;
        return sum_squares_ / kWindow;
    }
    std::array<float, kWindow + 1> rates_{}, squares_{};
    float sum_ = 0, sum_squares_ = 0, mean_ = 0;
    float q_ = 3, p_ = 30, error_ = 1, x_ = 0, last_ = 0, wanted_ = 0;
    int at_ = 0;
};

template <class Fft = Fft64>
class Filters {
    using Finder = VibrationFinder<Fft>;
public:
    void init(const Settings& s) {
        *this = {};
        s_ = s;
        for (auto& a : axes_) {
            a.lulu.init(s.lulu_samples);
            a.low_pass.init(s.main_lpf_hz, s.looptime_us * 1e-6f);
            for (auto& n : a.notch) n.tune(350, s.looptime_us, 1.0f);
            a.second.tune(150, s.looptime_us, 1.0f);
            a.kalman.init(s.kalman_q);
        }
        s_.notch = s.notch && s.method == NotchMethod::Inav;
        s_.second_notch = s_.notch && s.second_notch;
        steady_on_ = s.notch && s.method == NotchMethod::Betaflight;
        if (steady_on_) steady_.init({s.looptime_us, float(s.notch_min_hz), kSteadyMaxHz, s.notch_q / 100.0f});
        if (s_.notch) finder_.init(s.notch_min_hz, s.looptime_us, s.fine_peaks);
    }
    void set_wanted_rate(int axis, float rate) { axes_[size_t(axis)].kalman.wanted(rate); }
    void set_main_cutoff(float hz) { for (auto& a : axes_) a.low_pass.set_cutoff(hz); }

    void run(std::span<float, 3> rate) {
        std::array<float, 3> before_notch;
        for (int i = 0; i < 3; ++i) {
            Axis& a = axes_[i];
            float v = rate[i];
            if (s_.lulu_samples) v = a.lulu(v);
            if (s_.main_lpf_hz) v = a.low_pass(v);
            before_notch[i] = v;
            if (s_.notch) for (auto& n : a.notch) v = n(v);
            if (s_.second_notch) v = a.second(v);
            rate[i] = v;
        }
        if (steady_on_) steady_.run(rate);
        if (s_.kalman_q) for (int i = 0; i < 3; ++i) rate[i] = axes_[i].kalman(rate[i]);
        if (!s_.notch) return;
        const int axis = finder_.add(before_notch);
        if (axis < 0) return;
        const auto& hz = finder_.frequencies();
        for (int i = 0; i < Finder::kPeaks; ++i) {
            if (hz[i] > 0) { axes_[axis].notch[i].tune(uint16_t(hz[i]), s_.looptime_us, s_.notch_q / 100.0f); ++retunes; }
        }
        if (s_.second_notch && hz[0] > 0) axes_[axis].second.tune(uint16_t(hz[0]), s_.looptime_us, s_.second_notch_q / 100.0f);
        for (int i = 0; i < Finder::kPeaks; ++i) shown_hz[axis][i] = uint16_t(hz[i]);
    }
    uint32_t retunes = 0;
    uint16_t shown_hz[3][Finder::kPeaks]{};         // for the blackbox

private:
    struct Axis { Lulu lulu; LowPass low_pass; std::array<Notch, Finder::kPeaks> notch; Notch second; RateKalman kalman; };
    std::array<Axis, 3> axes_{};
    Finder finder_;
    SteadyNotches<> steady_;
    bool steady_on_ = false;
    Settings s_{};
};
}  // namespace gyro
