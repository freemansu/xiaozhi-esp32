#ifndef IMU_SYNC_FRAME_MUXER_H_
#define IMU_SYNC_FRAME_MUXER_H_

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio_capture.h"
#include "imu_capture.h"
#include "uart_sink.h"

namespace imu_sync {

class FrameMuxer {
public:
    FrameMuxer(AudioCapture* a, ImuCapture* i, UartSink* sink);

    bool Start();

    uint32_t StatTickCount() const { return stat_ticks_; }

private:
    static void TaskTrampoline(void* arg);
    void Loop();

    void EmitAudio(const AudioCapture::Frame& f);
    void EmitImu(const ImuCapture::Frame& f);
    void EmitStat(uint64_t now_us);

    AudioCapture* audio_;
    ImuCapture*   imu_;
    UartSink*     sink_;
    TaskHandle_t  task_ = nullptr;
    uint16_t      stat_seq_ = 0;
    uint64_t      last_stat_us_ = 0;
    uint32_t      stat_ticks_ = 0;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_FRAME_MUXER_H_
