// @verifies [SPEC-IR-37] docs/SPECIFICATION.md
/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The u-blox driver on AbstractX's UART and coroutine runtime, against a model of the receiver that
 * hears a command only at its own baud rate and answers with UBX-ACK, MON-VER and solutions.
 *  1. u-blox 8, 10 and 6 start at 9600 baud: found, switched to 115200, set up (air 2 g, NMEA off, the
 *     right messages, the right rate) and their position, speed and accuracy arrive
 *  2. the receiver goes silent: lost after 1 s, set up again when it is back
 *  3. no receiver: no hang, no sample
 *  4. time-only and dead-reckoning fixes, and a fix without the "ok" flag, are no position
 *  5. a refused setup command: the driver starts again and gives no sample
 *  6. from the UART into the packet for INAV ([SPEC-FLIGHT-17]), in whole numbers
 */
#undef NDEBUG
#include "ublox_gps.hpp"
#include "gps_packet.hpp"
#include "abstractx/abstractx.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace abstractx;
using namespace abstractx::drivers::gps;

namespace {

class TestTimer : public hal::ITimer {
public:
    uint64_t now{0};
    uint64_t get_time_us() const override { return now; }
    uint32_t get_time_ms() const override { return static_cast<uint32_t>(now / 1000u); }
    void delay_us(uint32_t) override { assert(false && "the driver must not block"); }
    void delay_ms(uint32_t) override { assert(false && "the driver must not block"); }
    void advance(uint64_t us) { now += us; (void)expire_sleeps(now, false); }
protected:
    Alarm arm_alarm(uint64_t) noexcept override { return Alarm::Polled; }
};

struct Receiver {
    int      generation{8};
    uint32_t baud{9600};
    bool     present{true};
    uint8_t  nak_id{0xFF};         // refuses this CFG message
    uint8_t  fix{3}, flags{1}, sats{9};
    uint32_t hacc_mm{1500}, vacc_mm{2500};

    int  dyn_model{-1}, period_ms{1000};
    bool nmea_on{true};
    bool pvt{false};
    bool old_messages{false};
    std::vector<uint8_t> out{};
    std::string          rx{};
    uint64_t             next_us{0};

    static void put32(std::vector<uint8_t>& v, size_t at, uint32_t x) { for (size_t i = 0; i < 4; ++i) v[at + i] = static_cast<uint8_t>(x >> (8 * i)); }

    void frame(uint8_t cls, uint8_t id, const std::vector<uint8_t>& p) {
        std::vector<uint8_t> f{0xB5, 0x62, cls, id, static_cast<uint8_t>(p.size()), static_cast<uint8_t>(p.size() >> 8)};
        f.insert(f.end(), p.begin(), p.end());
        uint8_t a = 0, b = 0;
        for (size_t i = 2; i < f.size(); ++i) { a = static_cast<uint8_t>(a + f[i]); b = static_cast<uint8_t>(b + a); }
        f.push_back(a);
        f.push_back(b);
        out.insert(out.end(), f.begin(), f.end());
    }

    void hear(uint32_t at_baud, std::span<const uint8_t> d) {
        if (!present || at_baud != baud) return;
        rx.append(reinterpret_cast<const char*>(d.data()), d.size());
        if (rx.rfind("$PUBX,41,1,0003,0001,", 0) == 0) {
            assert(rx.size() > 2 && rx.substr(rx.size() - 2) == "\r\n");
            uint8_t x = 0;
            const size_t star = rx.find('*');
            for (size_t i = 1; i < star; ++i) x = static_cast<uint8_t>(x ^ static_cast<uint8_t>(rx[i]));
            assert(std::stoul(rx.substr(star + 1, 2), nullptr, 16) == x && "NMEA checksum");
            baud = static_cast<uint32_t>(std::stoul(rx.substr(21)));
            rx.clear();
            return;
        }
        const auto* p = reinterpret_cast<const uint8_t*>(rx.data());
        assert(rx.size() >= 8 && p[0] == 0xB5 && p[1] == 0x62);
        const size_t n = p[4] | (p[5] << 8);
        assert(rx.size() == n + 8);
        const auto ck = ubx_fletcher16(std::span<const uint8_t>(p + 2, n + 4));
        assert(ck.first == p[6 + n] && ck.second == p[7 + n]);
        command(p[2], p[3], std::vector<uint8_t>(p + 6, p + 6 + n));
        rx.clear();
    }

    void command(uint8_t cls, uint8_t id, const std::vector<uint8_t>& p) {
        if (cls == 0x0A && id == 0x04) {   // MON-VER; a u-blox 8 answers with more than 256 bytes
            std::vector<uint8_t> v(40 + 30 * 9, 0);
            const auto text = [&v](size_t at, const char* s) { for (size_t i = 0; s[i] != 0; ++i) v[at + i] = static_cast<uint8_t>(s[i]); };
            text(0, "EXT CORE 3.01");
            text(30, generation == 8 ? "00080000" : (generation == 10 ? "000A0000" : "00040007"));
            if (generation == 8) text(100, "PROTVER=18.00");
            if (generation == 10) text(100, "PROTVER=34.10");
            if (generation == 6) v.resize(40);
            frame(cls, id, v);
            return;
        }
        assert(cls == 0x06);
        bool ok = id != nak_id;
        if (id == 0x8A) {
            ok = ok && generation == 10;
            for (size_t i = 4; ok && i < p.size();) {
                const uint32_t key = static_cast<uint32_t>(p[i] | (p[i + 1] << 8) | (p[i + 2] << 16)) | (static_cast<uint32_t>(p[i + 3]) << 24);
                const bool two = (key >> 28) == 3u;
                const int val = two ? p[i + 4] | (p[i + 5] << 8) : p[i + 4];
                i += two ? 6 : 5;
                if (key == 0x20110021) dyn_model = val;
                if (key == 0x209100bb) nmea_on = val != 0;
                if (key == 0x20910007) pvt = val != 0;
                if (key == 0x30210001) period_ms = val;
            }
        } else if (ok) {
            assert(generation != 10 && "protocol above 23.1 has no old configuration messages here");
            if (id == 0x24) { assert(p.size() == 36); dyn_model = p[2]; }
            if (id == 0x08) period_ms = p[0] | (p[1] << 8);
            if (id == 0x01 && p[0] == 0xF0 && p[1] == 0) nmea_on = p[2] != 0;
            if (id == 0x01 && p[0] == 0x01 && p[1] == 0x07) { if (generation < 7) ok = false; else pvt = p[2] != 0; }
            if (id == 0x01 && p[0] == 0x01 && p[1] == 0x02) old_messages = p[2] != 0;
        }
        frame(0x05, ok ? 1 : 0, {cls, id});
    }

    // One solution: 37.5 N, 122.25 W, 123.45 m, 1.2 m/s North, 0.8 m/s West, 0.5 m/s up
    void solution() {
        if (nmea_on) { const std::string s = "$GPGGA,,,,,,0,,,,,,,,*66\r\n"; out.insert(out.end(), s.begin(), s.end()); }
        if (pvt) {
            std::vector<uint8_t> v(92, 0);
            v[20] = fix; v[21] = flags; v[23] = sats;
            put32(v, 24, static_cast<uint32_t>(-1222500000)); put32(v, 28, 375000000); put32(v, 36, 123450);
            put32(v, 40, hacc_mm); put32(v, 44, vacc_mm);
            put32(v, 48, 1200); put32(v, 52, static_cast<uint32_t>(-800)); put32(v, 56, static_cast<uint32_t>(-500));
            v[76] = 150;
            frame(0x01, 0x07, v);
        }
        if (old_messages) {
            std::vector<uint8_t> st(16, 0), pos(28, 0), sol(52, 0), vel(36, 0);
            st[4] = fix; st[5] = flags;
            put32(pos, 4, static_cast<uint32_t>(-1222500000)); put32(pos, 8, 375000000); put32(pos, 16, 123450);
            put32(pos, 20, hacc_mm); put32(pos, 24, vacc_mm);
            sol[10] = fix; sol[11] = flags; sol[44] = 150; sol[47] = sats;
            put32(vel, 4, 120); put32(vel, 8, static_cast<uint32_t>(-80)); put32(vel, 12, static_cast<uint32_t>(-50));
            frame(0x01, 0x02, pos); frame(0x01, 0x03, st); frame(0x01, 0x06, sol); frame(0x01, 0x12, vel);
        }
    }

    void tick(uint64_t now) {
        if (now < next_us) return;
        next_us = now + static_cast<uint64_t>(period_ms) * 1000u;
        if (present) solution();
    }
};

class TestUart : public hal::IUart {
public:
    uint32_t sent_sum{2166136261u};
public:
    TestUart(TestTimer& t, Receiver& r) : timer_(t), gps_(r) { ring_.set_deadline_hook(&TestUart::arm, this); }
    void init(uint32_t b) override { baud = b; }
    bool set_baud_rate(uint32_t b) override { baud = b; return true; }
    void write_byte(uint8_t) override { assert(false && "blocking write"); }
    void puts(const char*) override { assert(false && "blocking write"); }
    size_t write(std::span<const uint8_t>) override { assert(false && "blocking write"); return 0; }
    bool read_byte(uint8_t&) override { return false; }
    size_t read(std::span<uint8_t>) override { return 0; }
    void flush() override {}
    hal::UartRxRingBase* rx_ring() noexcept override { return &ring_; }

    void tick() {
        if (tx_busy_) {
            tx_busy_ = false;
            hal::UartResult res{};
            res.bytes_transferred = tx_.data.size();
            (void)push_completion_from_isr(tx_, res);
            set_hardware_idle_from_isr();
        }
        gps_.tick(timer_.now);
        // 1 ms of line time; at a wrong rate the receiver's bytes are noise
        const size_t n = std::min<size_t>(gps_.out.size(), std::max<size_t>(1u, gps_.baud / 10000u));
        if (n != 0) {
            auto mem = ring_.dma_region();
            for (size_t i = 0; i < n; ++i) mem[wr_++ % mem.size()] = gps_.baud == baud ? gps_.out[i] : static_cast<uint8_t>(gps_.out[i] * 7u + 3u);
            gps_.out.erase(gps_.out.begin(), gps_.out.begin() + static_cast<std::ptrdiff_t>(n));
            ring_.produced_from_isr(n, true);
        }
        if (armed_ && timer_.now >= due_) { armed_ = false; ring_.deadline_from_isr(token_); }
    }
    uint32_t baud{0};

protected:
    void start_hardware_transfer_from_isr(const hal::UartTxRequest& r) noexcept override {
        for (const uint8_t byte : r.data) sent_sum = (sent_sum ^ byte) * 16777619u;   // every byte the driver sends, in order
        gps_.hear(baud, r.data);
        tx_ = r;          // done at the next tick, as by an interrupt
        tx_busy_ = true;
    }

private:
    static void arm(void* ctx, uint32_t us, uint32_t token) {
        auto* u = static_cast<TestUart*>(ctx);
        u->due_ = u->timer_.now + us; u->token_ = token; u->armed_ = true;
    }
    TestTimer& timer_;
    Receiver& gps_;
    hal::UartRxRing<64, 8> ring_;
    uint32_t wr_{0}, token_{0};
    uint64_t due_{0};
    bool armed_{false};
    hal::UartTxRequest tx_{};
    bool tx_busy_{false};
};

struct Bench {
    TestTimer timer{};
    Receiver  rx{};
    TestUart  uart{timer, rx};
    UbloxGps  gps{uart, timer};
    int       samples{0};
    GpsSample last{};
    void start() {
        assert(abstractx::spawn(gps.run([](void* c, const GpsSample& s) { auto* b = static_cast<Bench*>(c); ++b->samples; b->last = s; }, this), "gps"));
    }
    void run_ms(int ms) {
        for (int i = 0; i < ms; ++i) {
            timer.advance(1000);
            uart.tick();
            for (int k = 0; k < 8; ++k) (void)abstractx::step();
        }
    }
    void finish() { gps.stop(); run_ms(5000); }   // the task ends before its objects do
};

} // namespace

int main() {
    for (const int generation : {8, 10, 6}) {
        Bench b;
        b.rx.generation = generation;
        b.start();
        b.run_ms(8000);
        assert(b.gps.state() == UbloxGps::State::Receiving && b.uart.baud == 115200 && b.rx.baud == 115200);
        assert(b.gps.version().hw == generation);
        assert(b.rx.dyn_model == 7 && "air 2 g, not automotive (4)");
        assert(!b.rx.nmea_on && b.rx.pvt == (generation != 6) && b.rx.old_messages == (generation == 6));
        assert(b.rx.period_ms == (generation == 6 ? 200 : 125));
        const int before = b.samples;
        b.run_ms(2000);
        assert(std::abs(b.samples - before - 2000 / b.rx.period_ms) <= 1);
        const GpsSample& s = b.last;
        assert(s.valid && s.fix_type == GpsFixType::Fix3D && s.num_sats == 9 && s.hdop_centi == 150);
        assert(s.latitude_1e7 == 375000000 && s.longitude_1e7 == -1222500000 && s.altitude_cm == 12345);
        assert(s.vel_n_cms == 120 && s.vel_e_cms == -80 && s.vel_d_cms == -50 && s.eph_cm == 150 && s.epv_cm == 250);
        b.finish();
        std::printf("[+] 1 u-blox %d: found at 9600, set up, %d Hz; sum of all bytes sent %08x\n", generation, 1000 / b.rx.period_ms, b.uart.sent_sum);
        // Recorded 2026-12-27 before the set-up became a list of steps: the same bytes in the same order, for each generation
        assert(b.uart.sent_sum == (generation == 8 ? 0xaf44e22cu : generation == 10 ? 0x700dbd62u : 0x1e6dcf3eu));
    }
    {
        Bench b;
        b.start();
        b.run_ms(8000);
        b.rx.present = false;
        const int n = b.samples;
        b.run_ms(1100);
        assert(b.gps.timeouts() == 1 && b.samples <= n + 1);
        b.rx = Receiver{};               // plugged in again: power-on settings
        b.rx.next_us = b.timer.now;
        b.run_ms(12000);
        assert(b.gps.state() == UbloxGps::State::Receiving && b.samples > n + 5 && b.rx.dyn_model == 7);
        b.finish();
        std::puts("[+] 2 silent for 1 s: lost, set up again when it is back");
    }
    {
        Bench b;
        b.rx.present = false;
        b.start();
        b.run_ms(60000);
        assert(b.samples == 0 && b.gps.timeouts() > 5);
        b.finish();
        std::puts("[+] 3 no receiver: no hang, no sample");
    }
    {
        Bench b;
        b.start();
        b.run_ms(8000);
        for (const auto& [fix, flags] : std::vector<std::pair<int, int>>{{0, 1}, {1, 1}, {4, 1}, {5, 1}, {3, 0}}) {
            b.rx.fix = static_cast<uint8_t>(fix);
            b.rx.flags = static_cast<uint8_t>(flags);
            b.run_ms(400);
            assert(b.last.fix_type == GpsFixType::NoFix && !b.last.valid);
        }
        b.rx.fix = 2;
        b.rx.flags = 1;
        b.run_ms(400);
        assert(b.last.fix_type == GpsFixType::Fix2D && pkt::get_gps(board::gps_packet(b.last)).fix == 2 && "INAV needs a 3D fix: it is told that this is none");
        b.finish();
        std::puts("[+] 4 only a 2D or 3D fix with the ok flag is a position");
    }
    {
        Bench b;
        b.rx.nak_id = 0x24;
        b.start();
        b.run_ms(20000);
        assert(b.samples == 0 && b.gps.timeouts() >= 2);
        b.finish();
        std::puts("[+] 5 setup refused: starts again, no sample");
    }
    {
        Bench b;
        b.start();
        b.run_ms(8000);
        const abstractx::Tlp64 t = board::gps_packet(b.last);
        const pkt::Gps g = pkt::get_gps(t);
        assert(pkt::is(t, pkt::kGps) && pkt::gps_layout_ok(t) && t.wire.timestamp_ns == b.last.timestamp_ns);
        assert(g.lat_1e7 == b.last.latitude_1e7 && g.lon_1e7 == b.last.longitude_1e7 && g.alt_mm == b.last.altitude_cm * 10);
        assert(std::abs(g.north_mms - 1200) <= 10 && std::abs(g.east_mms + 800) <= 10 && g.down_mms == -500);
        assert(g.fix == 3 && g.eph_cm == 150 && g.epv_cm == 250 && g.sats == 9);
        b.finish();
        std::puts("[+] 6 the packet for INAV: position, speed north, east and down, accuracy, satellites");
    }
    std::puts("test_ublox_gps: PASS");
}
