#ifndef IMU_SYNC_IMU_CAPTURE_H_
#define IMU_SYNC_IMU_CAPTURE_H_

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>
#include <esp_timer.h>

#include "qma6100p.h"

namespace imu_sync {

class ImuCapture {
public:
    struct Frame {
        uint64_t ts_us;
        uint16_t seq;
        int16_t  ax, ay, az;
    };

    // dev must outlive this object. hz must be a value supported by Qma6100p::SetOdr.
    ImuCapture(Qma6100p* dev, int hz);
    ~ImuCapture();

    // Start hardware timer + worker task. Returns false on failure.
    bool Start();

    // Pop one frame from the ringbuffer (blocking with timeout). Returns true on success.
    bool Pop(Frame* out, TickType_t timeout_ticks);

    // Copies the latest sampled frame without consuming the UART/muxer stream.
    bool Latest(Frame* out);

    uint32_t DropCount() const { return drop_count_; }

private:
    static void TimerCb(void* arg);
    static void WorkerTaskTrampoline(void* arg);
    void WorkerLoop();

    Qma6100p*            dev_;
    int                  hz_;
    StreamBufferHandle_t ring_ = nullptr;
    TaskHandle_t         worker_ = nullptr;
    esp_timer_handle_t   timer_ = nullptr;
    uint16_t             seq_ = 0;
    uint64_t             last_ts_us_ = 0;
    uint32_t             drop_count_ = 0;
    Frame                latest_{};
    bool                 has_latest_ = false;
    portMUX_TYPE         latest_mux_ = portMUX_INITIALIZER_UNLOCKED;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_IMU_CAPTURE_H_
