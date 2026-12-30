// @verifies [SPEC-IR-37] docs/SPECIFICATION.md
// SPDX-License-Identifier: GPL-3.0-or-later
// ImuStream against a model of the ICM-42688-P behind AbstractX's I/O engine, on the real clock. As the engine does, the model refuses every
// request to the chip while the stream is on.
//  1. the chip is set up and its samples arrive
//  2. a gap of 0.25 s changes nothing: the chip is not set up again
//  3. the chip loses its settings and is silent: set up again, never sooner than 0.3 s after the last sample (INAV disarms after 0.2 s)
//  4. the chip is gone for 3 s: no hang; set up when it is back
#undef NDEBUG
#include "imu_stream.hpp"
#include "abstractx/abstractx.hpp"
#include "asp_tlp_msg.hpp"
#include <cassert>
#include <cstdio>
#include <string_view>

using namespace abstractx;
namespace regs = abstractx::drivers::imu::icm42688p_regs;

namespace {
MpscTlpRing<> g_requests, g_results;
coro::CoroutineIoEngine g_io{g_requests, g_results};
uint32_t g_guarded = 0;
void guard() noexcept { ++g_guarded; }

struct Chip {
    bool present = true, set_up = false, stream = false, quiet = false;
    int resets = 0, refused = 0;
    uint64_t last_sample_us = 0, reset_at_us = 0;

    void answer(const Tlp64& t, uint64_t now) {
        const uint8_t tag = t.wire.tag;
        if (t.wire.type == ASP_TLP_TYPE_DMA_CFG) {
            const auto* c = reinterpret_cast<const asp_tlp_auto_dma_cfg_t*>(t.wire.payload);
            if (c->cmd == ASP_DMA_CMD_ENABLE) stream = true;
            if (c->cmd == ASP_DMA_CMD_DISABLE) stream = false;
            assert(g_results.push(Tlp64::make_hw_fusion_cpl(tag, ASP_STATUS_OK, c->cmd, c->channel_id)));
            return;
        }
        if (stream) {
            ++refused;
            assert(g_results.push(Tlp64::make_spi_cpl(tag, ASP_STATUS_BUS_LOCKED, {})));
            return;
        }
        const auto tx = TlpSpiView(t).tx_data();
        uint8_t rx[2] = {0, 0};
        if (present && (tx[0] & 0x80u) != 0 && (tx[0] & 0x7Fu) == regs::REG_WHO_AM_I) rx[1] = regs::WHO_AM_I_ICM42688P;
        if (present && tx[0] == regs::REG_DEVICE_CONFIG) { ++resets; set_up = false; reset_at_us = now; }
        if (present && tx[0] == regs::REG_INT_SOURCE0) set_up = true;
        assert(g_results.push(Tlp64::make_spi_cpl(tag, ASP_STATUS_OK, rx)));
    }
    void tick(uint64_t now) {
        Tlp64 t{};
        while (g_requests.pop(t)) answer(t, now);
        if (!present || !set_up || !stream || quiet) return;
        Tlp64 s{};
        s.wire.type = ASP_TLP_TYPE_DMA_STREAM;
        s.wire.channel = ASP_CHANNEL_TELEMETRY;
        s.wire.tag = 1;
        s.wire.timestamp_ns = now * 1000u;
        assert(g_results.push(s));
        last_sample_us = now;
    }
};
Chip g_chip;
uint32_t g_sent = 0;
void send(const Tlp64& t) { assert(t.wire.tag == 1); ++g_sent; }

void run_ms(uint32_t ms) {
    auto& timer = hal::get_timer_driver();
    const uint64_t end = timer.get_time_us() + uint64_t{ms} * 1000u;
    uint64_t next = 0;
    while (timer.get_time_us() < end) {
        const uint64_t now = timer.get_time_us();
        if (now >= next) { g_chip.tick(now); next = now + 1000; }
        (void)g_io.poll_completions();
        (void)abstractx::step();
    }
}
}  // namespace

int main() {
    static board::ImuStream stream{g_io, {0, 0}, {0, 5, 1}, 4000, &send, &guard};
    assert(abstractx::spawn(stream.run(), "imu"));
    run_ms(500);
    assert(g_chip.resets == 1 && g_sent > 100 && stream.lost() == 0 && std::string_view(stream.state()) == "on");
    std::printf("[+] 1 set up, %u samples\n", g_sent);

    g_chip.quiet = true;  run_ms(250);
    g_chip.quiet = false; run_ms(300);
    assert(g_chip.resets == 1 && stream.lost() == 0);
    std::puts("[+] 2 a gap of 0.25 s: not set up again");

    g_chip.set_up = false;                                       // its supply dipped
    const uint64_t last = g_chip.last_sample_us;
    const uint32_t before = g_sent;
    run_ms(1000);
    const uint64_t waited = g_chip.reset_at_us - last;
    assert(g_chip.resets == 2 && stream.lost() == 1 && g_sent > before + 100 && std::string_view(stream.state()) == "on");
    assert(waited >= 300'000 && waited < 450'000);
    std::printf("[+] 3 settings lost: set up again %llu ms after the last sample, and samples come\n", static_cast<unsigned long long>(waited / 1000));

    g_chip.present = g_chip.set_up = false;
    run_ms(3000);
    assert(g_chip.resets == 2 && std::string_view(stream.state()) == "wrong chip");
    g_chip.present = true;
    const uint32_t gone = g_sent;
    run_ms(1500);
    assert(g_chip.resets == 3 && g_sent > gone + 100 && g_guarded >= 4);
    assert(g_chip.refused == 0);                                 // no request while the stream was on
    std::puts("[+] 4 gone for 3 s: set up when it is back");
    std::puts("imu_restart_test: PASS");
}
