#include "frame_muxer.h"

#include <stdio.h>
#include <string.h>
#include <esp_timer.h>

#include "frame_codec.h"   // retained for easy revert to binary protocol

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

// ---------------------------------------------------------------------------
// Text-mode output (active mode).
//
// Per-sample line format:
//   <ts_us 16-char hex>,<ax 4-char hex>,<ay 4-char hex>,<az 4-char hex>\n
//
// All values are unsigned hex representations. Signed int16 axis readings
// are printed as 2's-complement bit patterns (e.g. -1 -> "FFFF"); receiver
// reconstructs the signed value with `if v >= 0x8000: v -= 0x10000`.
//
// Line length = 16 + 1 + 4 + 1 + 4 + 1 + 4 + 1 = 32 bytes. At 100 Hz IMU
// that's 3.2 KB/s on the wire — well under 921600 bps capacity.
// ---------------------------------------------------------------------------

void FrameMuxer::EmitAudio(const AudioCapture::Frame&) {
    // Suppressed in text mode. A per-audio-sample text format would emit 80x
    // more lines and is not currently needed for the IMU-only debug session.
}

void FrameMuxer::EmitImu(const ImuCapture::Frame& f) {
    // Split the 64-bit timestamp into two 32-bit halves to avoid `%llX`,
    // which is unreliable under ESP-IDF's nano printf (CONFIG_NEWLIB_NANO_FORMAT=y).
    const uint32_t ts_hi = static_cast<uint32_t>(f.ts_us >> 32);
    const uint32_t ts_lo = static_cast<uint32_t>(f.ts_us & 0xFFFFFFFFULL);
    char line[40];
    int n = snprintf(line, sizeof(line),
                     "%08X%08X,%04X,%04X,%04X\n",
                     static_cast<unsigned>(ts_hi),
                     static_cast<unsigned>(ts_lo),
                     static_cast<unsigned>(static_cast<uint16_t>(f.ax)),
                     static_cast<unsigned>(static_cast<uint16_t>(f.ay)),
                     static_cast<unsigned>(static_cast<uint16_t>(f.az)));
    if (n > 0 && n <= static_cast<int>(sizeof(line))) {
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line),
                          static_cast<size_t>(n));
    }
}

void FrameMuxer::EmitStat(uint64_t /*now_us*/) {
    // Suppressed in text mode — single-line CSV has no in-band STAT slot.
    // If you need device-side drop visibility, revert this file to its
    // pre-text-mode revision (search log for "tune(imu-sync): drop audio").
}

}  // namespace imu_sync
