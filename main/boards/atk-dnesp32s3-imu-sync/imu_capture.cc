#include "imu_capture.h"

#include <string.h>

namespace imu_sync {

namespace {
constexpr size_t kRingSlots = 32;   // ~320 ms buffered worst case
constexpr size_t kRingBytes = kRingSlots * sizeof(ImuCapture::Frame);
constexpr uint32_t kPeriodErrorUs = 15000;  // >15ms = jitter event
}  // namespace

ImuCapture::ImuCapture(Qma6100p* dev, int hz) : dev_(dev), hz_(hz) {}

ImuCapture::~ImuCapture() {
    if (timer_) { esp_timer_stop(timer_); esp_timer_delete(timer_); }
    if (worker_) { vTaskDelete(worker_); }
    if (ring_)   { vStreamBufferDelete(ring_); }
}

bool ImuCapture::Start() {
    ring_ = xStreamBufferCreate(kRingBytes, sizeof(Frame));
    if (!ring_) return false;

    if (xTaskCreatePinnedToCore(&WorkerTaskTrampoline, "imu_worker",
                                /*stack*/ 4096, this,
                                /*prio*/ 6, &worker_, /*core*/ 1) != pdPASS) {
        return false;
    }

    const esp_timer_create_args_t args = {
        .callback = &TimerCb,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "imu_tick",
        .skip_unhandled_events = true,
    };
    if (esp_timer_create(&args, &timer_) != ESP_OK) return false;

    const uint64_t period_us = 1000000ULL / hz_;
    if (esp_timer_start_periodic(timer_, period_us) != ESP_OK) return false;
    return true;
}

void ImuCapture::TimerCb(void* arg) {
    auto* self = static_cast<ImuCapture*>(arg);
    // ESP_TIMER_TASK dispatch runs this in the esp_timer service task, not an ISR.
    // Use the plain task notify API; the *FromISR variant + portYIELD_FROM_ISR
    // would corrupt port_switch_flag here.
    xTaskNotifyGive(self->worker_);
}

void ImuCapture::WorkerTaskTrampoline(void* arg) {
    static_cast<ImuCapture*>(arg)->WorkerLoop();
}

void ImuCapture::WorkerLoop() {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        const uint64_t now = (uint64_t)esp_timer_get_time();
        if (last_ts_us_ != 0 && (now - last_ts_us_) > kPeriodErrorUs) {
            drop_count_++;   // jitter counted as drop
        }
        last_ts_us_ = now;

        Qma6100p::Sample s{};
        // NOTE: ReadSample always returns true (ReadRegs aborts on I2C failure),
        // so the false branch is dead code — left for future-proofing if the
        // driver gains a non-aborting variant.
        if (!dev_->ReadSample(&s)) {
            drop_count_++;
            continue;
        }

        Frame f{};
        f.ts_us = now;
        f.seq   = seq_++;
        f.ax    = s.ax;
        f.ay    = s.ay;
        f.az    = s.az;

        portENTER_CRITICAL(&latest_mux_);
        latest_ = f;
        has_latest_ = true;
        portEXIT_CRITICAL(&latest_mux_);

        size_t sent = xStreamBufferSend(ring_, &f, sizeof(f), 0);
        if (sent != sizeof(f)) drop_count_++;
    }
}

bool ImuCapture::Pop(Frame* out, TickType_t timeout) {
    size_t got = xStreamBufferReceive(ring_, out, sizeof(Frame), timeout);
    return got == sizeof(Frame);
}

bool ImuCapture::Latest(Frame* out) {
    bool ok;
    portENTER_CRITICAL(&latest_mux_);
    ok = has_latest_;
    if (ok) {
        *out = latest_;
    }
    portEXIT_CRITICAL(&latest_mux_);
    return ok;
}

}  // namespace imu_sync
