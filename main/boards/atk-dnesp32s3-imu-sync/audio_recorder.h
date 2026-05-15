#ifndef IMU_SYNC_AUDIO_RECORDER_H_
#define IMU_SYNC_AUDIO_RECORDER_H_

#include <stdint.h>
#include <stdio.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio_capture.h"
#include "uart_sink.h"

namespace imu_sync {

class AudioRecorder {
public:
    static constexpr int kDisplayPointCount = 80;

    struct DisplaySnapshot {
        uint32_t rms = 0;
        uint32_t peak = 0;
        uint32_t clipped = 0;
        uint32_t dropped = 0;
        uint32_t seconds = 0;
        bool recording = false;
        int16_t waveform[kDisplayPointCount] = {};
    };

    AudioRecorder(AudioCapture* audio, UartSink* sink);
    ~AudioRecorder();

    bool Start();
    bool GetDisplaySnapshot(DisplaySnapshot* out) const;

    bool IsRunning() const { return task_ != nullptr; }
    const char* LastError() const { return last_error_; }

private:
    static void TaskTrampoline(void* arg);
    void Loop();

    bool MountSdCard();
    bool OpenNextFile(uint64_t now_us);
    void CloseFile();
    bool EmitStatus(uint64_t now_us);
    bool MaybeRotateFile(uint64_t now_us);
    bool CreateRecordDir();
    void UpdateDisplaySnapshot(const AudioCapture::Frame& frame, uint32_t frame_peak);
    static bool WriteWavHeader(FILE* file, uint32_t data_bytes);
    static uint32_t AbsSample(int16_t sample);

    AudioCapture* audio_ = nullptr;
    UartSink*     sink_ = nullptr;
    TaskHandle_t  task_ = nullptr;
    FILE*         file_ = nullptr;
    uint32_t      file_index_ = 0;
    uint64_t      file_start_us_ = 0;
    uint64_t      last_report_us_ = 0;
    uint64_t      data_bytes_ = 0;
    uint32_t      last_drop_count_ = 0;
    bool          mounted_ = false;
    mutable portMUX_TYPE snapshot_lock_ = portMUX_INITIALIZER_UNLOCKED;
    DisplaySnapshot snapshot_ = {};
    uint64_t      display_sum_sq_ = 0;
    uint32_t      display_samples_ = 0;
    uint32_t      display_peak_ = 0;
    uint32_t      display_clipped_ = 0;
    char          path_[128] = {};
    char          io_buffer_[8192] = {};
    char          last_error_[64] = "not started";
};

}  // namespace imu_sync

#endif  // IMU_SYNC_AUDIO_RECORDER_H_
