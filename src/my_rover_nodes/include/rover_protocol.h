// rover_protocol.h — Pi<->STM32 serial protocol, receive side.
// Header-only, no OS or ROS dependencies. Must match PiLink.cpp on the STM32.
//
// Frame: [0xA5][type][len][payload (len bytes)][crc_lo][crc_hi]
// CRC-16/CCITT-FALSE (init 0xFFFF, poly 0x1021) over type + len + payload.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace rover {

constexpr uint8_t  kSync          = 0xA5;
constexpr uint8_t  kMsgImu        = 0x01;
constexpr size_t   kImuPayloadLen = 33;
constexpr uint8_t  kMsgWheels        = 0x02;
constexpr size_t   kWheelsPayloadLen = 21;
constexpr size_t   kMaxPayloadLen = 43;   // largest length we accept (kMaxFrameLen 48 - 5)

// Velocity command (0x10), Pi -> STM32. Payload (6 bytes, little-endian):
//   seq u8, flags u8, left_target i16, right_target i16
// Targets are per-side speeds in units of 0.1 counts/s (negative = reverse).
// flags bit 0: 1 = enabled (PID drives to the targets), 0 = brake (targets ignored).
constexpr uint8_t  kMsgVelocityCmd        = 0x10;
constexpr size_t   kVelocityCmdPayloadLen = 6;
constexpr size_t   kVelocityCmdFrameLen   = 3 + kVelocityCmdPayloadLen + 2;   // 11
constexpr uint8_t  kCmdFlagEnabled        = 0x01;

inline uint16_t crc16CcittFalse(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

struct ImuMsg {
    uint8_t  seq;
    uint32_t timestamp_ms;   // STM32 clock
    float    yaw;            // rad, wrapped to +-pi
    float    gyro[3];        // rad/s
    float    accel[3];       // m/s^2
};

// Assumes a little-endian host (true for the Pi and the STM32).
inline ImuMsg decodeImu(const uint8_t* p) {
    ImuMsg m;
    m.seq = p[0];
    std::memcpy(&m.timestamp_ms, p + 1, 4);
    std::memcpy(&m.yaw,          p + 5, 4);
    std::memcpy(m.gyro,          p + 9, 12);
    std::memcpy(m.accel,         p + 21, 12);
    return m;
}

// Wheels (0x02): seq u8, ts u32, then cumulative signed counts in the
// firmware's wheel order: LF, LR, RF, RR.
struct WheelsMsg {
    uint8_t  seq;
    uint32_t timestamp_ms;   // STM32 clock, same clock as the IMU message
    int32_t  count[4];       // LF, LR, RF, RR
};

inline WheelsMsg decodeWheels(const uint8_t* p) {
    WheelsMsg m;
    m.seq = p[0];
    std::memcpy(&m.timestamp_ms, p + 1, 4);
    std::memcpy(m.count,         p + 5, 16);
    return m;
}

// Builds a complete 0x10 frame into out[] (must hold kVelocityCmdFrameLen bytes).
// Returns the number of bytes written.
inline size_t encodeVelocityCmd(uint8_t seq, bool enabled, int16_t left, int16_t right, uint8_t* out) {
    const uint16_t l = static_cast<uint16_t>(left);
    const uint16_t r = static_cast<uint16_t>(right);
    out[0] = kSync;
    out[1] = kMsgVelocityCmd;
    out[2] = static_cast<uint8_t>(kVelocityCmdPayloadLen);
    out[3] = seq;
    out[4] = enabled ? kCmdFlagEnabled : 0;
    out[5] = static_cast<uint8_t>(l & 0xFF);
    out[6] = static_cast<uint8_t>(l >> 8);
    out[7] = static_cast<uint8_t>(r & 0xFF);
    out[8] = static_cast<uint8_t>(r >> 8);
    const uint16_t crc = crc16CcittFalse(out + 1, 2 + kVelocityCmdPayloadLen);   // type + len + payload
    out[9]  = static_cast<uint8_t>(crc & 0xFF);
    out[10] = static_cast<uint8_t>(crc >> 8);
    return kVelocityCmdFrameLen;
}

struct ParserStats {
    uint32_t framesOk       = 0;
    uint32_t crcFailures    = 0;
    uint32_t badLengths     = 0;
    uint32_t bytesDiscarded = 0;   // bytes skipped while hunting for a sync byte
};

// Feed raw bytes in; complete, CRC-valid frames come out through the callback
// as onFrame(type, payload, length). The payload pointer is only valid during the call.
class FrameParser {
public:
    template <typename OnFrame>
    void feed(const uint8_t* data, size_t n, OnFrame&& onFrame) {
        buf_.insert(buf_.end(), data, data + n);
        size_t pos = 0;                                   // start of unconsumed data
        for (;;) {
            // hunt for sync
            while (pos < buf_.size() && buf_[pos] != kSync) { pos++; stats_.bytesDiscarded++; }
            if (buf_.size() - pos < 3) break;             // need sync + type + len
            const uint8_t type = buf_[pos + 1];
            const uint8_t len  = buf_[pos + 2];
            if (len > kMaxPayloadLen) {                   // false sync: skip just this byte
                stats_.badLengths++; pos++; continue;
            }
            const size_t frameLen = 3 + len + 2;
            if (buf_.size() - pos < frameLen) break;      // wait for more bytes
            const uint8_t* f = &buf_[pos];
            const uint16_t rx = f[3 + len] | (static_cast<uint16_t>(f[4 + len]) << 8);
            if (rx != crc16CcittFalse(f + 1, 2 + len)) {  // bad frame: drop only the sync byte
                stats_.crcFailures++; pos++; continue;
            }
            stats_.framesOk++;
            onFrame(type, f + 3, static_cast<size_t>(len));
            pos += frameLen;
        }
        buf_.erase(buf_.begin(), buf_.begin() + pos);
    }
    const ParserStats& stats() const { return stats_; }

private:
    std::vector<uint8_t> buf_;
    ParserStats stats_;
};

}  // namespace rover