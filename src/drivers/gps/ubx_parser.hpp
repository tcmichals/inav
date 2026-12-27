/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - U-Blox UBX Binary Protocol Parser & Config Frame Serializer
 *
 * Port of the message part of INAV's io/gps_ublox.c (external/inav): u-blox 6/7 (NAV-POSLLH,
 * NAV-STATUS, NAV-SOL, NAV-VELNED), 8/9/10 (NAV-PVT), MON-VER, ACK and the setup messages.
 * Zero dynamic memory allocations. Stateful FSM parser with Fletcher-16 CRC.
 */

#ifndef UBX_PARSER_HPP
#define UBX_PARSER_HPP

#include "gps_types.hpp"
#include <cstdint>
#include <cstddef>
#include <array>
#include <span>
#include <optional>
#include <cstring>
#include <algorithm>
#include <string_view>
#include <utility>

namespace abstractx::drivers::gps {

// @from inav io/gps_ublox.c: gpsNewFrameUBLOX, gpsParseFrameUBLOX, gpsMapFixType | unchecked [SPEC-DRV-02]: reads the receiver's messages

// ---------------------------------------------------------------------------
// Fletcher-16 Checksum Calculator (UBX standard)
// ---------------------------------------------------------------------------
constexpr std::pair<uint8_t, uint8_t> ubx_fletcher16(std::span<const uint8_t> data) noexcept {
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    for (uint8_t byte : data) {
        ck_a += byte;
        ck_b += ck_a;
    }
    return {ck_a, ck_b};
}

// ---------------------------------------------------------------------------
// Encoded UBX Packet Container for Configuration Wire Frames
// ---------------------------------------------------------------------------
struct UbxWirePacket {
    std::array<uint8_t, 128> data{};
    size_t len{0};
};

enum class UbxAck : uint8_t { None, Waiting, Ack, Nak };

// Hardware generation (6, 7, 8, 9, 10; 0 = unknown) and protocol version (0.0 when not reported)
struct UbxVersion {
    uint8_t hw{0};
    uint8_t major{0};
    uint8_t minor{0};
    [[nodiscard]] constexpr bool gt(uint8_t mj, uint8_t mn) const noexcept { return major > mj || (major == mj && minor > mn); }
    [[nodiscard]] constexpr bool gte(uint8_t mj, uint8_t mn) const noexcept { return major > mj || (major == mj && minor >= mn); }
};

struct UbxKeyValue {
    uint32_t key;
    uint16_t value;
};

// ---------------------------------------------------------------------------
// UBX Binary Protocol Parser & Serializer Class
// ---------------------------------------------------------------------------
class UbxParser {
public:
    static constexpr uint8_t SYNC1 = 0xB5;
    static constexpr uint8_t SYNC2 = 0x62;
    static constexpr size_t kMaxPayload = 640;   // MON-VER of a u-blox 8 is longer than 256 bytes

    constexpr UbxParser() noexcept = default;

    void reset() noexcept {
        state_ = State::Sync1;
        ck_a_ = 0;
        ck_b_ = 0;
        payload_idx_ = 0;
        payload_len_ = 0;
        msg_class_ = 0;
        msg_id_ = 0;
    }

    // Process a single byte from stream. Returns true if a valid sample was decoded.
    bool parse_byte(uint8_t byte, uint64_t timestamp_ns = 0) noexcept {
        switch (state_) {
            case State::Sync1:
                if (byte == SYNC1) state_ = State::Sync2;
                break;

            case State::Sync2:
                if (byte == SYNC2) {
                    state_ = State::Class;
                    ck_a_ = 0;
                    ck_b_ = 0;
                } else {
                    state_ = State::Sync1;
                }
                break;

            case State::Class:
                msg_class_ = byte;
                update_crc(byte);
                state_ = State::Id;
                break;

            case State::Id:
                msg_id_ = byte;
                update_crc(byte);
                state_ = State::LenLo;
                break;

            case State::LenLo:
                payload_len_ = byte;
                update_crc(byte);
                state_ = State::LenHi;
                break;

            case State::LenHi:
                payload_len_ |= static_cast<uint16_t>(byte) << 8;
                update_crc(byte);
                payload_idx_ = 0;
                if (payload_len_ > payload_buf_.size()) {
                    state_ = State::Sync1; // Overlong payload reject
                } else if (payload_len_ == 0) {
                    state_ = State::CkA;
                } else {
                    state_ = State::Payload;
                }
                break;

            case State::Payload:
                if (payload_idx_ < payload_buf_.size()) {
                    payload_buf_[payload_idx_] = byte;
                }
                update_crc(byte);
                payload_idx_++;
                if (payload_idx_ >= payload_len_) {
                    state_ = State::CkA;
                }
                break;

            case State::CkA:
                expected_ck_a_ = byte;
                state_ = State::CkB;
                break;

            case State::CkB:
                state_ = State::Sync1;
                if (expected_ck_a_ == ck_a_ && byte == ck_b_) {
                    return decode_packet(timestamp_ns);
                }
                break;
        }
        return false;
    }

    const GpsSample& latest_sample() const noexcept { return sample_; }

    // -----------------------------------------------------------------------
    // Configuration Packet Serializers (U-Blox 6/7/8/9 & M10)
    // -----------------------------------------------------------------------

    // UBX-CFG-PRT: Set UART baudrate (Class 0x06, ID 0x00, Len 20)
    static UbxWirePacket make_cfg_prt(uint32_t baudrate) noexcept {
        std::array<uint8_t, 20> payload{};
        payload[0] = 1; // PortID = UART1
        // Mode: 8N1 (0x08D0)
        payload[4] = 0xD0;
        payload[5] = 0x08;
        // Baud rate (uint32_t)
        payload[8]  = static_cast<uint8_t>(baudrate & 0xFF);
        payload[9]  = static_cast<uint8_t>((baudrate >> 8) & 0xFF);
        payload[10] = static_cast<uint8_t>((baudrate >> 16) & 0xFF);
        payload[11] = static_cast<uint8_t>((baudrate >> 24) & 0xFF);
        // inProtoMask: UBX | NMEA (0x0003)
        payload[12] = 0x03;
        // outProtoMask: UBX (0x0001)
        payload[14] = 0x01;

        return wrap_packet(0x06, 0x00, payload);
    }

    // UBX-CFG-RATE (0x06 0x08): measurement period, every measurement a solution, GPS time
    static UbxWirePacket make_cfg_rate(uint16_t rate_ms) noexcept {
        const std::array<uint8_t, 6> payload{lo(rate_ms), hi(rate_ms), 1, 0, 1, 0};
        return wrap_packet(0x06, 0x08, payload);
    }

    // UBX-CFG-NAV5 (0x06 0x24): INAV's default_payload with the platform model. Models (gps_ublox.h):
    // 3 pedestrian, 4 automotive, 6 air 1 g, 7 air 2 g (INAV's default), 8 air 4 g.
    static constexpr uint8_t kDynModelAir2g = 7;
    static UbxWirePacket make_cfg_nav5(uint8_t model = kDynModelAir2g) noexcept {
        std::array<uint8_t, 36> payload{0xFF, 0xFF, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00,
                                        0x05, 0x00, 0xFA, 0x00, 0xFA, 0x00, 0x64, 0x00, 0x2C, 0x01, 0x00, 0x3C,
                                        0x00, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        payload[2] = model;
        payload[3] = 3;    // fix mode: auto 2D/3D
        return wrap_packet(0x06, 0x24, payload);
    }

    // UBX-CFG-MSG (0x06 0x01): how often a message is sent on this port, 0 = off
    static UbxWirePacket make_cfg_msg(uint8_t cls, uint8_t id, uint8_t rate) noexcept {
        return wrap_packet(0x06, 0x01, std::array<uint8_t, 3>{cls, id, rate});
    }

    // UBX-MON-VER poll (0x0A 0x04)
    static UbxWirePacket make_mon_ver_poll() noexcept {
        return wrap_packet(0x0A, 0x04, std::array<uint8_t, 0>{});
    }

    // UBX-CFG-VALSET (0x06 0x8A) to RAM, protocol above 23.1. value_bytes: 1 (U1/E1) or 2 (U2).
    static constexpr uint8_t kCfgValset = 0x8A;
    static UbxWirePacket make_cfg_valset(std::span<const UbxKeyValue> values, size_t value_bytes) noexcept {
        std::array<uint8_t, 100> payload{};
        payload[0] = 1;   // version
        payload[1] = 1;   // layer: RAM
        size_t n = 4;
        for (const UbxKeyValue& v : values) {
            if (n + 4u + value_bytes > payload.size()) break;
            for (size_t b = 0; b < 4u; ++b) payload[n++] = static_cast<uint8_t>(v.key >> (8u * b));
            payload[n++] = lo(v.value);
            if (value_bytes == 2u) payload[n++] = hi(v.value);
        }
        return wrap_packet(0x06, kCfgValset, std::span<const uint8_t>(payload.data(), n));
    }

    // The answer to the last configuration message (UBX-ACK)
    void expect_ack(uint8_t cfg_msg_id) noexcept {
        ack_msg_ = cfg_msg_id;
        ack_ = UbxAck::Waiting;
    }
    [[nodiscard]] UbxAck ack() const noexcept { return ack_; }

    void clear_version() noexcept { version_ = UbxVersion{}; }
    [[nodiscard]] const UbxVersion& version() const noexcept { return version_; }

private:
    enum class State : uint8_t {
        Sync1,
        Sync2,
        Class,
        Id,
        LenLo,
        LenHi,
        Payload,
        CkA,
        CkB
    };

    State state_{State::Sync1};
    uint8_t msg_class_{0};
    uint8_t msg_id_{0};
    uint16_t payload_len_{0};
    uint16_t payload_idx_{0};
    uint8_t ck_a_{0};
    uint8_t ck_b_{0};
    uint8_t expected_ck_a_{0};
    std::array<uint8_t, kMaxPayload> payload_buf_{};
    GpsFixType next_fix_type_{GpsFixType::NoFix};
    bool new_position_{false};
    bool new_speed_{false};
    UbxAck ack_{UbxAck::None};
    uint8_t ack_msg_{0};
    UbxVersion version_{};
    GpsSample sample_{};

    void update_crc(uint8_t byte) noexcept {
        ck_a_ += byte;
        ck_b_ += ck_a_;
    }

    static constexpr uint8_t lo(uint16_t v) noexcept { return static_cast<uint8_t>(v & 0xFFu); }
    static constexpr uint8_t hi(uint16_t v) noexcept { return static_cast<uint8_t>(v >> 8u); }

    template <typename T>
    [[nodiscard]] T field(size_t at) const noexcept {
        T v{};
        std::memcpy(&v, &payload_buf_[at], sizeof(T));
        return v;
    }

    // gpsConstrainEPE() on a value in mm
    static uint16_t accuracy_cm(uint32_t mm) noexcept { return static_cast<uint16_t>(std::min<uint32_t>(mm / 10u, 9999u)); }

    // int16_t as gpsSol.velNED, limited instead of wrapped
    static int16_t speed_cms(int32_t cms) noexcept { return static_cast<int16_t>(std::clamp<int32_t>(cms, -32767, 32767)); }

    // gpsMapFixType(): dead reckoning (1, 4) and time only (5) are no position fix
    static GpsFixType map_fix(bool valid, uint8_t ubx) noexcept {
        if (valid && ubx == 2u) return GpsFixType::Fix2D;
        if (valid && ubx == 3u) return GpsFixType::Fix3D;
        return GpsFixType::NoFix;
    }

    static uint16_t course_decideg(int32_t course_1e5) noexcept {
        if (course_1e5 < 0) course_1e5 += 36000000;
        return static_cast<uint16_t>((course_1e5 / 10000) % 3600);
    }

    // gpsParseFrameUBLOX(): true when both a new position and a new speed have arrived
    bool decode_packet(uint64_t timestamp_ns) noexcept {
        if (msg_class_ == 0x01) {
            decode_nav();
        } else if (msg_class_ == 0x05 && payload_len_ >= 2u) {   // ACK: class and id of the message
            if (ack_ == UbxAck::Waiting && payload_buf_[0] == 0x06 && payload_buf_[1] == ack_msg_) {
                ack_ = (msg_id_ == 0x01) ? UbxAck::Ack : UbxAck::Nak;
            }
        } else if (msg_class_ == 0x0A && msg_id_ == 0x04 && payload_len_ >= 40u) {
            decode_version();
        }
        if (!new_position_ || !new_speed_) return false;
        new_position_ = new_speed_ = false;
        sample_.timestamp_ns = timestamp_ns;
        sample_.valid = sample_.fix_type != GpsFixType::NoFix;
        return true;
    }

    void decode_nav() noexcept {
        if (msg_id_ == 0x07 && payload_len_ >= 84u) {            // NAV-PVT
            next_fix_type_ = map_fix((payload_buf_[21] & 0x01u) != 0u, payload_buf_[20]);
            sample_.fix_type = next_fix_type_;
            sample_.num_sats = payload_buf_[23];
            sample_.longitude_1e7 = field<int32_t>(24);
            sample_.latitude_1e7 = field<int32_t>(28);
            sample_.altitude_cm = field<int32_t>(36) / 10;
            sample_.eph_cm = accuracy_cm(field<uint32_t>(40));
            sample_.epv_cm = accuracy_cm(field<uint32_t>(44));
            sample_.vel_n_cms = speed_cms(field<int32_t>(48) / 10);
            sample_.vel_e_cms = speed_cms(field<int32_t>(52) / 10);
            sample_.vel_d_cms = speed_cms(field<int32_t>(56) / 10);
            sample_.ground_course_decideg = course_decideg(field<int32_t>(64));
            sample_.hdop_centi = std::min<uint16_t>(field<uint16_t>(76), 9999u);
            new_position_ = new_speed_ = true;
        } else if (msg_id_ == 0x02 && payload_len_ >= 28u) {     // NAV-POSLLH
            sample_.longitude_1e7 = field<int32_t>(4);
            sample_.latitude_1e7 = field<int32_t>(8);
            sample_.altitude_cm = field<int32_t>(16) / 10;
            sample_.eph_cm = accuracy_cm(field<uint32_t>(20));
            sample_.epv_cm = accuracy_cm(field<uint32_t>(24));
            if (next_fix_type_ != GpsFixType::NoFix) sample_.fix_type = next_fix_type_;
            new_position_ = true;
        } else if (msg_id_ == 0x03 && payload_len_ >= 16u) {     // NAV-STATUS
            next_fix_type_ = map_fix((payload_buf_[5] & 0x01u) != 0u, payload_buf_[4]);
            if (next_fix_type_ == GpsFixType::NoFix) sample_.fix_type = GpsFixType::NoFix;
        } else if (msg_id_ == 0x06 && payload_len_ >= 52u) {     // NAV-SOL
            next_fix_type_ = map_fix((payload_buf_[11] & 0x01u) != 0u, payload_buf_[10]);
            if (next_fix_type_ == GpsFixType::NoFix) sample_.fix_type = GpsFixType::NoFix;
            sample_.num_sats = payload_buf_[47];
            sample_.hdop_centi = std::min<uint16_t>(field<uint16_t>(44), 9999u);
        } else if (msg_id_ == 0x12 && payload_len_ >= 36u) {     // NAV-VELNED, cm/s
            sample_.vel_n_cms = speed_cms(field<int32_t>(4));
            sample_.vel_e_cms = speed_cms(field<int32_t>(8));
            sample_.vel_d_cms = speed_cms(field<int32_t>(12));
            sample_.ground_course_decideg = course_decideg(field<int32_t>(24));
            new_speed_ = true;
        }
    }

    // MON-VER: 30 bytes software, 10 bytes hardware, then 30-byte extensions ("PROTVER=18.00")
    void decode_version() noexcept {
        const auto text = [this](size_t at, size_t n) {
            const std::string_view v(reinterpret_cast<const char*>(&payload_buf_[at]), n);
            return v.substr(0, v.find('\0'));
        };
        constexpr std::array<std::pair<std::string_view, uint8_t>, 7> kHardware{{
            {"00040005", 5}, {"00040007", 6}, {"00070000", 7}, {"00080000", 8}, {"00190000", 9}, {"000A0000", 10}, {"", 0}}};
        UbxVersion v{};
        const std::string_view hw = text(30, 10);
        for (const auto& [name, generation] : kHardware) {
            if (generation != 0u && hw == name) v.hw = generation;
        }
        for (size_t at = 40; at + 30u <= payload_len_ && v.hw >= 8u; at += 30u) {
            const std::string_view ext = text(at, 30);
            if (ext.size() < 9u || ext.substr(0, 7) != "PROTVER") continue;
            unsigned major = 0, minor = 0, digits = 0;
            bool fraction = false;
            for (const char c : ext.substr(8)) {
                if (c == '.' && !fraction) { fraction = true; continue; }
                if (c < '0' || c > '9') break;
                const unsigned d = static_cast<unsigned>(c - '0');
                if (!fraction) major = major * 10u + d;
                else if (digits < 2u) { minor = minor * 10u + d; ++digits; }
            }
            if (digits == 1u) minor *= 10u;
            v.major = static_cast<uint8_t>(std::min(major, 255u));
            v.minor = static_cast<uint8_t>(minor);
            break;
        }
        version_ = v;
    }

    static UbxWirePacket wrap_packet(uint8_t cls, uint8_t id, std::span<const uint8_t> payload) noexcept {
        UbxWirePacket wire{};
        const size_t n = std::min(payload.size(), wire.data.size() - 8u);
        wire.data[0] = SYNC1;
        wire.data[1] = SYNC2;
        wire.data[2] = cls;
        wire.data[3] = id;
        wire.data[4] = static_cast<uint8_t>(n & 0xFFu);
        wire.data[5] = static_cast<uint8_t>(n >> 8u);
        std::copy_n(payload.begin(), n, wire.data.begin() + 6);
        const auto [ck_a, ck_b] = ubx_fletcher16(std::span<const uint8_t>(&wire.data[2], 4u + n));
        wire.data[6 + n] = ck_a;
        wire.data[7 + n] = ck_b;
        wire.len = 8 + n;
        return wire;
    }
};

} // namespace abstractx::drivers::gps

#endif // UBX_PARSER_HPP
