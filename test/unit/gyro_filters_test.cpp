// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-07] [SPEC-IR-08] [SPEC-IR-09] [SPEC-IR-10] docs/SPECIFICATION.md: the C++ gyro filters against the original C files of INAV and Betaflight
#include "catch_amalgamated.hpp"
#include "gyro_filters.hpp"
#include "inav_reference.h"
#include "betaflight_reference.h"
#include <memory>
#include <cstdlib>
#include <fstream>
#include <random>
#include <vector>
using Catch::Approx;
using Sample = std::array<float, 3>;
namespace {
constexpr uint32_t kLoop = 500;                               // us, INAV's default control period
struct InavFft {                                              // INAV's FFT library behind our interface
    void init() {}
    void transform(std::array<float, 64>& d) { reference_fft(d.data(), magnitude_.data()); }
    void magnitude(std::array<float, 64>& out) const { std::copy_n(magnitude_.begin(), 32, out.begin()); }
    std::array<float, 64> magnitude_{};
};
struct Setup { const char* name; int lulu; int mode; int lpf; bool notch, second; int kalman = 0; };
gyroConfig_t inav(const Setup& s) {
    gyroConfig_t c{};
    c.gyro_main_lpf_hz = uint16_t(s.lpf); c.gyroFilterMode = uint8_t(s.mode);
    c.gyroLuluEnabled = s.lulu > 0; c.gyroLuluSampleCount = uint8_t(s.lulu);
    c.dynamicGyroNotchEnabled = s.notch; c.dynamicGyroNotchMode = s.second ? DYNAMIC_NOTCH_MODE_3D : DYNAMIC_NOTCH_MODE_2D;
    c.dynamicGyroNotchQ = 120; c.dynamicGyroNotch3dQ = 200; c.dynamicGyroNotchMinHz = 50;
    c.kalmanEnabled = s.kalman > 0; c.kalman_q = uint16_t(s.kalman);
    return c;
}
gyro::Settings ours(const Setup& s, bool fine = false) {
    return {.looptime_us = kLoop, .main_lpf_hz = uint16_t(s.mode == GYRO_FILTER_MODE_OFF ? 0 : s.lpf), .lulu_samples = uint8_t(s.lulu),
            .notch = s.notch, .second_notch = s.notch && s.second, .notch_q = 120, .second_notch_q = 200, .notch_min_hz = 50, .fine_peaks = fine, .kalman_q = uint16_t(s.kalman)};
}
// Turning, three moving motor vibrations, noise and single spikes: everything the filters are for.
std::vector<Sample> flight(int seconds) {
    std::mt19937 rng(1);
    std::normal_distribution<float> noise(0, 3);
    std::vector<Sample> v(size_t(seconds) * 1000000 / kLoop);
    double p[3]{};
    for (size_t i = 0; i < v.size(); ++i) {
        const double t = i * kLoop * 1e-6;
        for (int m = 0; m < 3; ++m) p[m] += 2 * M_PI * (110 + 90 * m + 40 * std::sin(t * (0.7 + m))) * kLoop * 1e-6;
        for (int a = 0; a < 3; ++a) {
            v[i][a] = float(200 * std::sin(2 * M_PI * 1.5 * t + a) + 25 * std::sin(p[0] + a) + 15 * std::sin(p[1]) + 8 * std::sin(p[2])) + noise(rng);
            if (rng() % 500 == 0) v[i][a] += 400;
        }
    }
    return v;
}
// Largest difference to INAV over all samples and axes
template <class Fft> float compare(const Setup& s, const std::vector<Sample>& in, uint32_t& retunes, size_t from = 0) {
    const auto c = inav(s);
    reference_init(&c, kLoop);
    gyro::Filters<Fft> f;
    f.init(ours(s));
    float worst = 0;
    for (size_t i = 0; i < in.size(); ++i) {
        if (s.mode == GYRO_FILTER_MODE_DYNAMIC && i % 40 == 0) { const float hz = 80 + 70 * std::sin(i * 1e-3f); reference_cutoff(hz); f.set_main_cutoff(hz); }
        if (s.kalman) for (int k = 0; k < 3; ++k) { const float w = 200 * std::sin(6 * float(M_PI) * 0.5f * i * 1e-3f + k + 0.2f); reference_setpoint(k, w); f.set_wanted_rate(k, w); }
        Sample a = in[i], b = in[i];
        reference_run(a.data());
        f.run(b);
        for (int k = 0; k < 3; ++k) { REQUIRE(std::isfinite(b[k])); if (i >= from) worst = std::max(worst, std::fabs(a[k] - b[k])); }
    }
    retunes = f.retunes;
    return worst;
}
const Setup kSetups[] = {
    {"INAV defaults", 0, GYRO_FILTER_MODE_STATIC, 60, true, false},
    {"no notches", 0, GYRO_FILTER_MODE_STATIC, 60, false, false},
    {"3D notches", 0, GYRO_FILTER_MODE_STATIC, 60, true, true},
    {"low pass follows throttle", 0, GYRO_FILTER_MODE_DYNAMIC, 60, true, false},
    {"lulu 1", 1, GYRO_FILTER_MODE_STATIC, 60, true, false},
    {"lulu 15", 15, GYRO_FILTER_MODE_STATIC, 60, true, true},
    {"low pass off", 3, GYRO_FILTER_MODE_OFF, 60, true, true},
    {"low pass 0 Hz", 0, GYRO_FILTER_MODE_STATIC, 0, true, false},
    {"INAV defaults on a real board", 0, GYRO_FILTER_MODE_STATIC, 60, true, false, 100},
    {"Kalman 300 only", 0, GYRO_FILTER_MODE_OFF, 60, false, false, 300},
};
double strength(const std::vector<float>& v, double hz) {     // amplitude of one frequency
    double c = 0, s = 0;
    for (size_t i = 0; i < v.size(); ++i) { const double w = 2 * M_PI * hz * i * kLoop * 1e-6; c += v[i] * std::cos(w); s += v[i] * std::sin(w); }
    return 2 * std::hypot(c, s) / v.size();
}
}  // namespace

TEST_CASE("same as INAV, bit for bit, with INAV's FFT") {
    const auto in = flight(20);
    for (const auto& s : kSetups) {
        DYNAMIC_SECTION(s.name) {
            uint32_t moved = 0;
            CHECK(compare<InavFft>(s, in, moved) == 0.0f);
            CHECK((moved > 1000) == s.notch);                 // the comparison went through the notches
        }
    }
}
// Not compared in the first second: the 64 samples are mostly zero then, both FFTs see "peaks" in their own rounding errors, and the notches
// start in different places. After that a frequency can still round to the next whole Hz, for one update.
TEST_CASE("same as INAV with our FFT") {
    const auto in = flight(20);
    for (const auto& s : kSetups) {
        DYNAMIC_SECTION(s.name) {
            uint32_t moved = 0;
            const float d = compare<gyro::Fft64>(s, in, moved, 1000000 / kLoop);
            UNSCOPED_INFO("largest difference " << d << " deg/s");
            CHECK(d < 0.5f);                                  // deg/s
        }
    }
}
// Full scale back and forth, a stuck sensor, nothing at all, one step: the results stay finite, stay the same as the originals, and calm down.
TEST_CASE("extreme input") {
    const std::pair<const char*, float (*)(int)> inputs[] = {
        {"full scale every sample", [](int i) { return i % 2 ? 2000.0f : -2000.0f; }}, {"full scale at 250 Hz", [](int i) { return i / 4 % 2 ? 2000.0f : -2000.0f; }},
        {"stuck at full scale", [](int) { return 2000.0f; }}, {"zero", [](int) { return 0.0f; }}, {"one step", [](int i) { return i > 4000 ? 2000.0f : 0.0f; }}};
    for (const auto& [name, value] : inputs) {
        DYNAMIC_SECTION(name) {
            std::vector<Sample> in(12000);                    // then 2 s of nothing
            for (int i = 0; i < 8000; ++i) in[size_t(i)] = {value(i), -value(i), value(i) / 2};
            uint32_t moved = 0;
            for (const auto& s : kSetups) if (!s.kalman) CHECK(compare<InavFft>(s, in, moved) == 0.0f);   // INAV's Kalman breaks on these: fault 5
            const auto chosen = gyro::with_steady_notch(ours(kSetups[0]));
            gyro::Filters<> f;
            f.init(chosen);
            for (auto s : in) { f.run(s); for (float v : s) REQUIRE(std::fabs(v) < 6000); in.back() = s; }
            for (float v : in.back()) CHECK(std::fabs(v) < 0.01f);
        }
    }
}
TEST_CASE("our FFT gives the numbers of INAV's FFT") {
    std::mt19937 rng(2);
    std::normal_distribution<float> n(0, 100);
    gyro::Fft64 fft;
    fft.init();
    for (int run = 0; run < 1000; ++run) {
        std::array<float, 64> a, b, x{}, y{};
        for (auto& v : a) v = n(rng);
        b = a;
        reference_fft(a.data(), x.data());
        fft.transform(b);
        fft.magnitude(y);
        for (int i = 0; i < 32; ++i) CHECK(y[i] == Approx(x[i]).margin(0.01));
    }
}
TEST_CASE("notches take a vibration out and leave the turn") {
    for (double hz : {90.0, 150.0, 230.0, 320.0, 410.0}) {
        DYNAMIC_SECTION(hz << " Hz") {
            gyro::Filters<> with, without;
            Setup s{"", 0, GYRO_FILTER_MODE_STATIC, 500, true, false};
            with.init(ours(s));
            s.notch = false;
            without.init(ours(s));
            std::vector<float> a, b;
            for (int i = 0; i < 8000; ++i) {
                const double t = i * kLoop * 1e-6;
                const float v = float(100 * std::sin(2 * M_PI * 2 * t) + 30 * std::sin(2 * M_PI * hz * t));
                Sample x{v, v, v}, y = x;
                with.run(x); without.run(y);
                if (i >= 4000) { a.push_back(x[0]); b.push_back(y[0]); }
            }
            CHECK(strength(a, hz) < 0.25 * strength(b, hz));
            CHECK(strength(a, 2) == Approx(100).epsilon(0.05));
        }
    }
}
TEST_CASE("lulu removes one spike completely") {
    gyro::Lulu l;
    l.init(3);
    for (int i = 0; i < 100; ++i) CHECK(l(i == 50 ? 1000.0f : 10.0f) == (i < 6 ? Approx(10).margin(10) : Approx(10)));
}

// ---- Faults in INAV at the pin (docs/INAV_ISSUES.md). These pass while INAV has the fault: a failure after a merge means INAV fixed it. ----
TEST_CASE("INAV fault 1: the D-term filter type is ignored") {
    auto runs = [](int type, float (*wanted)(biquadFilter_t*, float)) {
        filter_t f{};
        filterApplyFnPtr run;
        reference_dterm(type, 110, kLoop, &f, &run);
        return reinterpret_cast<void*>(run) == reinterpret_cast<void*>(wanted);
    };
    CHECK(runs(FILTER_PT1, biquadFilterApply));
    CHECK(runs(FILTER_PT2, biquadFilterApply));
    CHECK(runs(FILTER_PT3, biquadFilterApply));
}
TEST_CASE("INAV fault 2: a frequency between two FFT steps is not corrected") {
    for (float right : {10.0f, 50.0f, 90.0f}) CHECK(reference_peak_bin(10, 20, 100, right) == 10.0f);   // left 20, peak 100
    // the top of the parabola through 20, 100, 90 is to the right
    CHECK(10 + (20 - 90) / (2 * (20 - 2 * 100 + 90.0f)) == Approx(10.39).margin(0.01));
}
TEST_CASE("INAV fault 3: noise pulls the notches away from a clear vibration") {
    const Setup s = kSetups[0];
    const auto c = inav(s);
    reference_init(&c, kLoop);
    gyro::Filters<> pre;
    pre.init(ours(kSetups[1]));
    gyro::SteadyNotches<> steady;
    const auto chosen = gyro::with_steady_notch({});
    steady.init({kLoop, float(chosen.notch_min_hz), gyro::kSteadyMaxHz, chosen.notch_q / 100.0f});
    std::mt19937 rng(3);
    std::normal_distribution<float> noise(0, 1);
    double inav_sum = 0, steady_sum = 0;
    int n = 0;
    for (int i = 0; i < 20000; ++i) {
        const float v = float(50 * std::sin(2 * M_PI * 160 * i * kLoop * 1e-6)) + noise(rng);
        Sample a{v, v, v}, b = a;
        reference_run(a.data());
        pre.run(b);
        steady.run(b);
        if (i < 4000) continue;
        double near_inav = 1e9, near_steady = 1e9;           // the notch closest to 160 Hz
        for (int p = 0; p < 3; ++p) {
            near_inav = std::min(near_inav, std::fabs(reference_peak_hz(0, p) - 160.0));
            near_steady = std::min(near_steady, std::fabs(steady.center_hz(0, p) - 160.0));
        }
        inav_sum += near_inav; steady_sum += near_steady; ++n;
    }
    WARN("160 Hz vibration, closest notch on average off by: INAV " << inav_sum / n << " Hz, Betaflight's method " << steady_sum / n << " Hz");
    CHECK(inav_sum / n > 8);
    CHECK(steady_sum / n < 3);
}

TEST_CASE("INAV fault 5: the Kalman filter gets stuck on not-a-number") {
    std::mt19937 rng(4);
    std::normal_distribution<float> noise(0, 0.05f);
    auto first_bad = [](auto&& filter, auto&& gyro_at, auto&& wanted_at) {
        for (int i = 0; i < 400000; ++i) if (!std::isfinite(filter(gyro_at(i), wanted_at(i)))) return i;
        return -1;
    };
    auto turns = [](int i) { return i / 4000 % 2 == 0; };         // 2 s turning, 2 s still
    auto rate = [&](int i) { return turns(i) ? float(200 * std::sin(9 * i * 0.0005)) : 0.0f; };
    auto wanted = [&](int i) { return turns(i) ? float(200 * std::sin(9 * i * 0.0005 + 0.2)) : 0.0f; };
    auto noisy = [&](int i) { return rate(i) + noise(rng); };
    gyroConfig_t c{};
    c.kalmanEnabled = 1; c.kalman_q = 100; c.gyroFilterMode = GYRO_FILTER_MODE_OFF;
    auto real_board = [](float r, float w) { reference_setpoint(0, w); float v[3]{r, 0, 0}; reference_run(v); return v[0]; };
    gyro::RateKalman ours;
    auto cpp = [&](float r, float w) { ours.wanted(w); return ours(r); };

    linux_kalman_init(100);
    const int on_linux = first_bad(linux_kalman, noisy, wanted);
    reference_init(&c, kLoop);
    const int on_board = first_bad(real_board, noisy, wanted), board_exact_zero = (reference_init(&c, kLoop), first_bad(real_board, rate, wanted));
    WARN("first bad sample: INAV for Linux with noise " << on_linux << "; INAV for boards with noise " << on_board << ", with exact zeros " << board_exact_zero);
    CHECK(on_linux > 0);
    CHECK(on_board == -1);
    CHECK(board_exact_zero > 0);
    ours.init(100);
    CHECK(first_bad(cpp, noisy, wanted) == -1);
    ours.init(100);
    CHECK(first_bad(cpp, rate, wanted) == -1);
    ours.init(100);
    cpp(NAN, 0);
    for (int i = 0; i < 100; ++i) cpp(5, 5);
    CHECK(std::isfinite(cpp(5, 5)));
}
// Does the Kalman filter help? The aircraft follows the stick 30 ms late; everything else as in the table for the notches.
TEST_CASE("Kalman filter, with and without") {
    std::string table = "\nerror, deg/s rms      chosen   + Kalman 100   + Kalman 300   INAV with Kalman 100\n";
    struct Case { const char* name; double amp, noise, turn, gust; };
    for (const auto& c : {Case{"calm, clean", 0, 0.3, 0, 0}, {"calm, vibration", 25, 1, 0, 0}, {"turning, clean", 0, 0.3, 100, 0}, {"turning, vibration", 25, 1, 100, 0},
                          {"fast turning", 25, 1, 400, 0}, {"gusts, no stick", 25, 1, 0, 60}, {"gusts and turning", 25, 1, 100, 60}, {"very noisy", 25, 6, 100, 0}}) {
        gyro::Filters<> f[4];
        for (int k = 0; k < 4; ++k) {
            auto s = ours(kSetups[0]);
            if (k < 3) s = gyro::with_steady_notch(s);
            s.kalman_q = k == 0 ? 0 : k == 2 ? 300 : 100;
            f[k].init(s);
        }
        std::mt19937 rng(6);
        std::normal_distribution<float> noise(0, 1);
        double e[4]{};
        int n = 0;
        for (int i = 0; i < 40000; ++i) {
            const double t = i * kLoop * 1e-6;
            const double real = c.turn * std::sin(2 * M_PI * 1.0 * t) + c.gust * std::sin(2 * M_PI * 4 * t) * std::sin(2 * M_PI * 0.7 * t);
            const float v = float(real + c.amp * std::sin(2 * M_PI * 160 * t) + 0.4 * c.amp * std::sin(2 * M_PI * 320 * t) + c.noise * noise(rng));
            for (int k = 0; k < 4; ++k) {
                f[k].set_wanted_rate(0, float(c.turn * std::sin(2 * M_PI * 1.0 * (t + 0.03))));
                Sample x{v, v, v};
                f[k].run(x);
                REQUIRE(std::isfinite(x[0]));
                if (i > 4000) e[k] += (x[0] - real) * (x[0] - real);
            }
            n += i > 4000;
        }
        char line[160];
        std::snprintf(line, sizeof line, "%-20s %8.2f %14.2f %14.2f %22.2f\n", c.name, std::sqrt(e[0] / n), std::sqrt(e[1] / n), std::sqrt(e[2] / n), std::sqrt(e[3] / n));
        table += line;
        CHECK(e[0] < e[1] * 1.02);                            // the reason to leave it off ([SPEC-IR-10])
        CHECK(e[0] < e[2] * 1.02);
    }
    WARN(table);
}

// ---- Betaflight's method ----
struct BetaflightSine { static void sincos(float x, float& s, float& c) { betaflight_sincos(x, &s, &c, 0); } };
// Largest difference, and the part of the samples that differ by more than 0.5 deg/s
template <class Sine> std::pair<float, double> against_betaflight(const std::vector<Sample>& in, uint32_t loop, int min_hz, int max_hz, int q) {
    betaflight_init(loop, uint16_t(min_hz), uint16_t(max_hz), uint16_t(q));
    gyro::SteadyNotches<Sine> f;
    f.init({loop, float(min_hz), float(max_hz), q / 100.0f});
    float worst = 0;
    int far = 0;
    for (const auto& sample : in) {
        Sample a = sample, b = sample;
        betaflight_run(a.data());
        f.run(b);
        float d = 0;
        for (int k = 0; k < 3; ++k) { REQUIRE(std::isfinite(b[k])); d = std::max(d, std::fabs(a[k] - b[k])); }
        worst = std::max(worst, d);
        far += d > 0.5f;
    }
    return {worst, double(far) / in.size()};
}
TEST_CASE("same as Betaflight") {
    const auto in = flight(20);
    for (auto [loop, min_hz, max_hz, q] : {std::tuple{500u, 100, 600, 300}, {500u, 30, 500, 260}, {500u, 50, 600, 200}, {250u, 50, 600, 200}, {125u, 100, 600, 300}, {125u, 50, 600, 120}}) {
        DYNAMIC_SECTION(loop << " us, " << min_hz << " to " << max_hz << " Hz, Q " << q / 100.0) {
            const auto same = against_betaflight<BetaflightSine>(in, loop, min_hz, max_hz, q);
            const auto exact = against_betaflight<gyro::ExactSine>(in, loop, min_hz, max_hz, q);
            WARN("with Betaflight's sine " << same.first << " deg/s; with the exact sine " << exact.first << " deg/s, " << 100 * exact.second << " % of samples over 0.5");
            CHECK(same.first == 0.0f);
            CHECK(exact.first < 15);                          // what flies: a weak peak taken once and not the other time
            CHECK(exact.second < 0.02);
        }
    }
}
// A turn that is known, plus vibration that is known: how far is the filtered gyro from the turn alone?
TEST_CASE("the chosen filters are better than INAV's in every case") {
    struct Case { const char* name; double hz[3], amp[3], noise, sweep; };
    const Case cases[] = {{"one at 160 Hz", {160, 0, 0}, {30, 0, 0}, 1, 0}, {"one, weak", {160, 0, 0}, {5, 0, 0}, 1, 0}, {"three", {130, 210, 290}, {25, 15, 8}, 1, 0},
        {"three, noisy", {130, 210, 290}, {25, 15, 8}, 3, 0}, {"three, moving", {130, 210, 290}, {25, 15, 8}, 1, 40}, {"moving, noisy", {130, 210, 290}, {25, 15, 8}, 3, 40},
        {"slow propellers", {80, 160, 240}, {25, 15, 8}, 1, 15}, {"low, 45 Hz", {45, 0, 0}, {30, 0, 0}, 1, 0}, {"low, 55 Hz", {55, 0, 0}, {30, 0, 0}, 1, 0}, {"low, 65 Hz", {65, 0, 0}, {30, 0, 0}, 1, 0},
        {"only noise", {0, 0, 0}, {0, 0, 0}, 3, 0}, {"no vibration", {0, 0, 0}, {0, 0, 0}, 0, 0}};
    std::string table = "\nerror, deg/s rms    no notch     INAV  Betaflight's defaults   chosen\n";
    for (const auto& c : cases) {
        const Setup s = kSetups[0], off = kSetups[1];
        const auto chosen_settings = gyro::with_steady_notch(ours(s));
        gyro::Filters<> none, like_inav, before_bf, chosen;
        none.init(ours(off)); before_bf.init(ours(off)); like_inav.init(ours(s)); chosen.init(chosen_settings);
        betaflight_init(kLoop, 100, 600, 300);
        std::mt19937 rng(5);
        std::normal_distribution<float> noise(0, 1);
        double e[4]{}, p[3]{};
        int n = 0;
        for (int i = 0; i < 24000; ++i) {
            const double t = i * kLoop * 1e-6, turn = 100 * std::sin(2 * M_PI * t);
            double v = turn + c.noise * noise(rng);
            for (int k = 0; k < 3; ++k) { p[k] += 2 * M_PI * (c.hz[k] + c.sweep * std::sin(1.3 * t)) * kLoop * 1e-6; v += c.amp[k] * std::sin(p[k]); }
            Sample x[4];
            for (auto& y : x) y = {float(v), float(v), float(v)};
            none.run(x[0]); like_inav.run(x[1]); before_bf.run(x[2]); betaflight_run(x[2].data()); chosen.run(x[3]);
            if (i > 4000) { ++n; for (int k = 0; k < 4; ++k) e[k] += (x[k][0] - turn) * (x[k][0] - turn); }
        }
        char line[160];
        std::snprintf(line, sizeof line, "%-18s %8.2f %8.2f %23.2f %8.2f\n", c.name, std::sqrt(e[0] / n), std::sqrt(e[1] / n), std::sqrt(e[2] / n), std::sqrt(e[3] / n));
        table += line;
        CHECK(e[3] < e[1]);
    }
    WARN(table);
}
// Recorded gyro data: three numbers in deg/s per line, one line per control period. GYRO_RECORDING names the file.
TEST_CASE("same as INAV on a recording", "[recording]") {
    const char* name = std::getenv("GYRO_RECORDING");
    if (!name) SKIP("GYRO_RECORDING is not set");
    std::ifstream f(name);
    std::vector<Sample> in;
    for (Sample s; f >> s[0] >> s[1] >> s[2];) in.push_back(s);
    REQUIRE(in.size() > 1000);
    in.resize(in.size() / 2 * 2);                             // INAV takes every second sample and keeps its place in a static that no init resets
    uint32_t moved = 0;
    for (const auto& s : kSetups) CHECK(compare<InavFft>(s, in, moved) == 0.0f);
}
