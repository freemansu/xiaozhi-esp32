#ifndef IMU_SYNC_FRAME_CODEC_H_
#define IMU_SYNC_FRAME_CODEC_H_

#include <stddef.h>
#include <stdint.h>

namespace imu_sync {

constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;

enum FrameType : uint8_t {
    kFrameAudio = 0x01,
    kFrameImu   = 0x02,
    kFrameStat  = 0xFF,
};

// Header(15) = SYNC(2) + TYPE(1) + LEN(2) + TS(8) + SEQ(2)
constexpr size_t kHeaderBytes = 15;
constexpr size_t kCrcBytes    = 2;
constexpr size_t kMaxPayload  = 480;  // AUDIO is the largest
constexpr size_t kMaxFrame    = kHeaderBytes + kMaxPayload + kCrcBytes; // 497

// CRC16-CCITT/FALSE: poly=0x1021, init=0xFFFF, no reflect, no xorout.
uint16_t Crc16Ccitt(const uint8_t* data, size_t len);

// Serialize a frame into `out` (capacity must be >= kMaxFrame).
// Returns total bytes written (always kHeaderBytes + payload_len + kCrcBytes).
// Asserts on payload_len > kMaxPayload.
size_t EncodeFrame(uint8_t* out, FrameType type, uint64_t ts_us, uint16_t seq,
                   const uint8_t* payload, uint16_t payload_len);

}  // namespace imu_sync

#endif  // IMU_SYNC_FRAME_CODEC_H_
