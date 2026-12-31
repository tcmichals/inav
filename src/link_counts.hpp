// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-39] docs/SPECIFICATION.md
// Both ends of every link: the E902's pages of counts against what INAV counted itself. Used on the flight thread only.
#pragma once
#include "packet_layout.hpp"
#include <cstring>

namespace links {
// What the recording and the stream carry: 32-bit words in this order (tools/link_report.py reads them). Every count runs from the
// first page this program took to the last one: the E902 may have run long before, and what it counted then is not this flight's.
struct Report {
    static constexpr uint32_t kMark = 0x314B4E4Cu;   // "LNK1"
    uint32_t pages;                          // pages of the first kind taken from the E902. 0: no E902, nothing below is known
    uint32_t e902_restarts;                  // its counts began again. What was lost around a restart is not known
    pkt::ByKind sent, arrived, lost;         // E902 to INAV
    uint32_t extra;                          // more arrived than were sent
    uint32_t motors_given;                   // INAV to E902: INAV's number of its newest command when the E902's page came
    pkt::FromLinux e902;                     // as the E902 counted; last_number and worst_us are the newest page's own
    pkt::Fpga fpga;                          // E902 and FPGA, as the E902 counted
};
static_assert(sizeof(Report) == 4 * (4 + 3 * pkt::kKinds + 7 + 9));

// total += now - before, count by count. False, and nothing added: a count went back, so the E902 started again in between.
template <class Counts> bool add_since(Counts& total, const Counts& before, const Counts& now) noexcept {
    constexpr size_t kWords = sizeof(Counts) / sizeof(uint32_t);
    uint32_t t[kWords], b[kWords], n[kWords];
    std::memcpy(t, &total, sizeof t);
    std::memcpy(b, &before, sizeof b);
    std::memcpy(n, &now, sizeof n);
    for (size_t i = 0; i < kWords; ++i) if (n[i] < b[i]) return false;
    for (size_t i = 0; i < kWords; ++i) t[i] += n[i] - b[i];
    std::memcpy(&total, t, sizeof t);
    return true;
}

class Compare {
public:
    void arrived(const pkt::Tlp64& t) noexcept { arrived_.count(t); }   // every packet INAV takes, before it is judged
    const Report& report() const noexcept { return r_; }

    // A page of counts. A page stands behind the packets it counts, so every one of them has arrived by now or never will.
    // False: no page that is known here.
    bool page(const pkt::Tlp64& t, uint32_t motors_given) noexcept {
        pkt::ByKind sent;
        if (pkt::get_counts(t, sent)) {
            bool again = false;
            for (uint32_t k = 0; k < pkt::kKinds; ++k) again = again || sent.n[k] < sent_.n[k];
            if (r_.pages != 0 && again) ++r_.e902_restarts;
            else if (r_.pages != 0) {
                for (uint32_t k = 0; k < pkt::kKinds; ++k) {
                    const uint32_t s = sent.n[k] - sent_.n[k], a = arrived_.n[k] - at_page_.n[k];
                    r_.sent.n[k] += s;
                    r_.arrived.n[k] += a;
                    if (s > a) r_.lost.n[k] += s - a; else r_.extra += a - s;
                }
            }
            sent_ = sent;
            at_page_ = arrived_;
            ++r_.pages;
            return true;
        }
        pkt::FromLinux motors;
        if (pkt::get_counts(t, motors)) {
            const uint32_t last = motors.last_number, worst = motors.worst_us;   // these two are no running counts
            motors.last_number = motors.worst_us = 0;
            if (have_motors_) (void)add_since(r_.e902, motors_, motors);
            motors_ = motors;
            have_motors_ = true;
            r_.e902.last_number = last;
            r_.e902.worst_us = worst;
            r_.motors_given = motors_given;
            return true;
        }
        pkt::Fpga fpga;
        if (!pkt::get_counts(t, fpga)) return false;
        if (have_fpga_) (void)add_since(r_.fpga, fpga_, fpga);
        fpga_ = fpga;
        have_fpga_ = true;
        return true;
    }

private:
    Report r_{};
    pkt::ByKind arrived_{}, sent_{}, at_page_{};   // INAV's own count; the E902's and INAV's at the page before
    pkt::FromLinux motors_{};                      // the E902's pages before
    pkt::Fpga fpga_{};
    bool have_motors_ = false, have_fpga_ = false;
};
}  // namespace links
