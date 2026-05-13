#include "frame_codec.h"

#include <stdlib.h>
#include <string.h>

namespace imu_sync {

uint16_t Crc16Ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

static inline void put_u16_le(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static inline void put_u64_le(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i));
}

size_t EncodeFrame(uint8_t* out, FrameType type, uint64_t ts_us, uint16_t seq,
                   const uint8_t* payload, uint16_t payload_len) {
    if (payload_len > kMaxPayload) {
        abort();
    }

    out[0] = kSync0;
    out[1] = kSync1;
    out[2] = (uint8_t)type;
    put_u16_le(&out[3], payload_len);
    put_u64_le(&out[5], ts_us);
    put_u16_le(&out[13], seq);

    if (payload_len > 0) {
        memcpy(&out[kHeaderBytes], payload, payload_len);
    }

    // CRC covers TYPE..PAYLOAD (start at &out[2], length = 1+2+8+2+payload_len)
    const size_t crc_span = 1 + 2 + 8 + 2 + payload_len;
    uint16_t crc = Crc16Ccitt(&out[2], crc_span);
    put_u16_le(&out[kHeaderBytes + payload_len], crc);

    return kHeaderBytes + payload_len + kCrcBytes;
}

}  // namespace imu_sync
