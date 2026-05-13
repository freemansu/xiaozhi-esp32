#include "frame_muxer.h"

#include <string.h>
#include <esp_timer.h>

#include "frame_codec.h"

namespace imu_sync {

namespace {
constexpr uint64_t kStatPeriodUs = 1000000ULL;  // 1 Hz
}

FrameMuxer::FrameMuxer(AudioCapture* a, ImuCapture* i, UartSink* sink)
    : audio_(a), imu_(i), sink_(sink) {}

bool FrameMuxer::Start() {
    return xTaskCreatePinnedToCore(&TaskTrampoline, "muxer",
                                   /*stack*/ 4096, this, /*prio*/ 5, &task_, /*core*/ 1)
           == pdPASS;
}

void FrameMuxer::TaskTrampoline(void* arg) {
    static_cast<FrameMuxer*>(arg)->Loop();
}

void FrameMuxer::Loop() {
    AudioCapture::Frame a{};
    ImuCapture::Frame   i{};
    bool have_a = false, have_i = false;

    auto maybe_emit_stat = [this]() {
        const uint64_t now = (uint64_t)esp_timer_get_time();
        if (now - last_stat_us_ >= kStatPeriodUs) {
            EmitStat(now);
            last_stat_us_ = now;
            ++stat_ticks_;
        }
    };

    for (;;) {
        if (!have_a && audio_) have_a = audio_->Pop(&a, 0);
        if (!have_i)           have_i = imu_->Pop(&i, 0);

        if (!have_a && !have_i) {
            // Nothing ready — block briefly. Both producers run at 100 Hz (10 ms
            // cadence); short wait bounds latency. Always check STAT here so the
            // heartbeat survives a dual-source stall.
            if (audio_) have_a = audio_->Pop(&a, pdMS_TO_TICKS(5));
            else        have_i = imu_->Pop(&i,   pdMS_TO_TICKS(10));
            maybe_emit_stat();
            continue;
        }

        bool pick_audio;
        if (have_a && have_i) pick_audio = (a.ts_us <= i.ts_us);
        else                  pick_audio = have_a;

        if (pick_audio) { EmitAudio(a); have_a = false; }
        else            { EmitImu(i);   have_i = false; }

        maybe_emit_stat();
    }
}

void FrameMuxer::EmitAudio(const AudioCapture::Frame& f) {
    uint8_t buf[kMaxFrame];
    size_t  n = EncodeFrame(buf, kFrameAudio, f.ts_us, f.seq,
                            reinterpret_cast<const uint8_t*>(f.pcm), sizeof(f.pcm));
    sink_->WriteFrame(buf, n);
}

void FrameMuxer::EmitImu(const ImuCapture::Frame& f) {
    uint8_t payload[6];
    memcpy(&payload[0], &f.ax, 2);
    memcpy(&payload[2], &f.ay, 2);
    memcpy(&payload[4], &f.az, 2);

    uint8_t buf[kMaxFrame];
    size_t  n = EncodeFrame(buf, kFrameImu, f.ts_us, f.seq, payload, sizeof(payload));
    sink_->WriteFrame(buf, n);
}

void FrameMuxer::EmitStat(uint64_t now_us) {
    uint32_t a_drop = audio_ ? audio_->DropCount() : 0;
    uint32_t i_drop = imu_->DropCount();
    uint32_t u_drop = sink_->DropCount();
    uint32_t up_ms  = (uint32_t)(now_us / 1000ULL);

    uint8_t payload[16];
    memcpy(&payload[0],  &a_drop, 4);
    memcpy(&payload[4],  &i_drop, 4);
    memcpy(&payload[8],  &u_drop, 4);
    memcpy(&payload[12], &up_ms,  4);

    uint8_t buf[kMaxFrame];
    size_t  n = EncodeFrame(buf, kFrameStat, now_us, stat_seq_++,
                            payload, sizeof(payload));
    sink_->WriteFrame(buf, n);
}

}  // namespace imu_sync
