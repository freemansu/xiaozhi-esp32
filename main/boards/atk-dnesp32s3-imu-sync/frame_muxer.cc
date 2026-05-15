#include "frame_muxer.h"

#include <stdio.h>
#include <string.h>
#include <esp_timer.h>

#include "config.h"
#include "frame_codec.h"   // retained for easy revert to binary protocol

namespace imu_sync {

namespace {
constexpr uint64_t kStatPeriodUs = 1000000ULL;  // 1 Hz

#if IMU_UART_EMIT_ENABLED
void FormatAxisG(int16_t counts, char* out, size_t out_size) {
    int32_t scaled = static_cast<int32_t>(counts) * 1000000 / 4096;
    const bool neg = scaled < 0;
    if (neg) {
        scaled = -scaled;
    }
    snprintf(out, out_size, "%s%d.%06u",
             neg ? "-" : "",
             static_cast<int>(scaled / 1000000),
             static_cast<unsigned>(scaled % 1000000));
}
#endif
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

// ---------------------------------------------------------------------------
// Text-mode output (active mode).
//
// Per-sample line format:
//   <ts_ms>,<ax_g>,<ay_g>,<az_g>\n
//
// Values are decimal. Timestamp is milliseconds since boot; axis readings are
// QMA6100P acceleration in g.
// ---------------------------------------------------------------------------

void FrameMuxer::EmitAudio(const AudioCapture::Frame&) {
    // Suppressed in text mode. A per-audio-sample text format would emit 80x
    // more lines and is not currently needed for the IMU-only debug session.
}

void FrameMuxer::EmitImu(const ImuCapture::Frame& f) {
#if !IMU_UART_EMIT_ENABLED
    (void)f;
    return;
#else
    // Decimal output. Timestamp is milliseconds since boot. A uint32_t
    // millisecond counter wraps after about 49.7 days.
    const uint32_t ts_ms = static_cast<uint32_t>(f.ts_us / 1000ULL);
    char ax_g[16];
    char ay_g[16];
    char az_g[16];
    FormatAxisG(f.ax, ax_g, sizeof(ax_g));
    FormatAxisG(f.ay, ay_g, sizeof(ay_g));
    FormatAxisG(f.az, az_g, sizeof(az_g));

    char line[64];
    int n = snprintf(line, sizeof(line),
                     "%u,%s,%s,%s\n",
                     static_cast<unsigned>(ts_ms),
                     ax_g, ay_g, az_g);
    if (n > 0 && n <= static_cast<int>(sizeof(line))) {
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line),
                          static_cast<size_t>(n));
    }
#endif
}

void FrameMuxer::EmitStat(uint64_t /*now_us*/) {
    // Suppressed in text mode — single-line CSV has no in-band STAT slot.
    // If you need device-side drop visibility, revert this file to its
    // pre-text-mode revision (search log for "tune(imu-sync): drop audio").
}

}  // namespace imu_sync
