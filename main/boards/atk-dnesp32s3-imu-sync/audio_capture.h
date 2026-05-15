#ifndef IMU_SYNC_AUDIO_CAPTURE_H_
#define IMU_SYNC_AUDIO_CAPTURE_H_

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/i2s_std.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

#include "config.h"

namespace imu_sync {

class AudioCapture {
public:
    struct Pins { gpio_num_t mclk, bclk, ws, din; };

    static constexpr int kSampleRate = AUDIO_INPUT_SAMPLE_RATE;
    static constexpr int kSamplesPerFrame = AUDIO_FRAME_SAMPLES;

    struct Frame {
        uint64_t ts_us;
        uint16_t seq;
        int16_t  pcm[kSamplesPerFrame];
    };

    // i2c_bus is used to talk to ES8388 codec (address 0x10).
    AudioCapture(i2c_master_bus_handle_t i2c_bus, uint8_t codec_addr, const Pins& pins);
    ~AudioCapture();

    bool Start();
    bool Pop(Frame* out, TickType_t timeout);
    uint32_t DropCount() const { return drop_count_; }

    // Read one byte from the ES8388 over the codec I2C device handle. Returns
    // 0xFF on transport error so a "dead" reading is visually obvious in a
    // probe dump. Safe to call after Start() since InitEs8388() adds the dev.
    uint8_t ReadCodecRegister(uint8_t reg) const;

private:
    static void TaskTrampoline(void* arg);
    void Loop();

    bool InitEs8388();
    bool InitI2s(const Pins& pins);

    i2c_master_bus_handle_t bus_;
    uint8_t                 codec_addr_;
    i2c_master_dev_handle_t codec_dev_ = nullptr;
    Pins                    pins_;
    i2s_chan_handle_t       rx_ = nullptr;
    StreamBufferHandle_t    ring_ = nullptr;
    TaskHandle_t            task_ = nullptr;
    uint16_t                seq_ = 0;
    uint32_t                drop_count_ = 0;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_AUDIO_CAPTURE_H_
