#ifndef IMU_SYNC_AUDIO_CAPTURE_H_
#define IMU_SYNC_AUDIO_CAPTURE_H_

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/i2s_std.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

namespace imu_sync {

class AudioCapture {
public:
    struct Pins { gpio_num_t mclk, bclk, ws, din; };

    static constexpr int kSampleRate     = 8000;
    static constexpr int kSamplesPerFrame = 80;    // 10 ms @ 8 kHz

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
