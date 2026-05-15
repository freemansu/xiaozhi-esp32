#include "audio_recorder.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <string.h>
#include <sys/stat.h>

#include <driver/sdspi_host.h>
#include <driver/spi_common.h>
#include <esp_err.h>
#include <esp_lvgl_port.h>
#include <esp_timer.h>
#include <esp_vfs_fat.h>
#include <sdmmc_cmd.h>

#include "config.h"

namespace imu_sync {

namespace {

// SD and LCD share SPI2. Holding the LVGL mutex while we touch the file
// system blocks the LVGL task from issuing new panel-io transactions, which
// is what prevents the spi_master.c:1420 bus_lock assert from firing when
// SDSPI's acquire/release races with esp_lcd's draws.
class SpiBusGuard {
public:
    SpiBusGuard() { held_ = lvgl_port_lock(0); }
    ~SpiBusGuard() {
        if (held_) {
            lvgl_port_unlock();
        }
    }
    bool held() const { return held_; }
private:
    bool held_ = false;
};

constexpr uint64_t kReportPeriodUs = 1000000ULL;
constexpr uint64_t kFilePeriodUs = static_cast<uint64_t>(AUDIO_RECORD_SECONDS) * 1000000ULL;
constexpr int kChannels = 1;
constexpr int kBitsPerSample = 16;
constexpr int kBytesPerSample = kBitsPerSample / 8;
constexpr uint32_t kMaxWavDataBytes = 0xFFFFFFFFu - 44u;

struct WindowStats {
    uint64_t sum_sq = 0;
    uint32_t samples = 0;
    uint32_t peak = 0;
    uint32_t clipped = 0;

    void Reset() {
        sum_sq = 0;
        samples = 0;
        peak = 0;
        clipped = 0;
    }
};

WindowStats g_stats;

void PutLe16(uint8_t* out, uint16_t value) {
    out[0] = static_cast<uint8_t>(value & 0xFF);
    out[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

void PutLe32(uint8_t* out, uint32_t value) {
    out[0] = static_cast<uint8_t>(value & 0xFF);
    out[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    out[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
    out[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}
}  // namespace

AudioRecorder::AudioRecorder(AudioCapture* audio, UartSink* sink)
    : audio_(audio), sink_(sink) {}

AudioRecorder::~AudioRecorder() {
    if (task_) {
        vTaskDelete(task_);
        task_ = nullptr;
    }
    CloseFile();
}

bool AudioRecorder::Start() {
    if (!audio_ || !sink_) {
        snprintf(last_error_, sizeof(last_error_), "no audio/sink");
        return false;
    }
    if (!MountSdCard()) {
        return false;
    }
    if (!CreateRecordDir()) {
        return false;
    }
    const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
    if (!OpenNextFile(now_us)) {
        return false;
    }
    last_drop_count_ = audio_->DropCount();
    if (xTaskCreatePinnedToCore(&TaskTrampoline, "audio_rec",
                                6144, this, 6, &task_, 1) != pdPASS) {
        snprintf(last_error_, sizeof(last_error_), "task_create fail");
        return false;
    }
    snprintf(last_error_, sizeof(last_error_), "ok");
    return true;
}

bool AudioRecorder::GetDisplaySnapshot(DisplaySnapshot* out) const {
    if (!out) {
        return false;
    }
    portENTER_CRITICAL(&snapshot_lock_);
    *out = snapshot_;
    portEXIT_CRITICAL(&snapshot_lock_);
    return true;
}

void AudioRecorder::TaskTrampoline(void* arg) {
    static_cast<AudioRecorder*>(arg)->Loop();
}

void AudioRecorder::Loop() {
    AudioCapture::Frame frame{};
    for (;;) {
        if (!audio_->Pop(&frame, pdMS_TO_TICKS(100))) {
            EmitStatus(static_cast<uint64_t>(esp_timer_get_time()));
            continue;
        }

        if (file_) {
            SpiBusGuard guard;
            const size_t written = fwrite(frame.pcm, 1, sizeof(frame.pcm), file_);
            if (written == sizeof(frame.pcm)) {
                data_bytes_ += written;
            }
        }

        uint32_t frame_peak = 0;
        for (int i = 0; i < AudioCapture::kSamplesPerFrame; ++i) {
            const uint32_t value = AbsSample(frame.pcm[i]);
            g_stats.sum_sq += static_cast<uint64_t>(value) * value;
            g_stats.samples++;
            if (value > g_stats.peak) {
                g_stats.peak = value;
            }
            if (value > frame_peak) {
                frame_peak = value;
            }
            if (value >= 32760) {
                g_stats.clipped++;
            }
        }
        UpdateDisplaySnapshot(frame, frame_peak);

        const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
        EmitStatus(now_us);
        MaybeRotateFile(now_us);
    }
}

bool AudioRecorder::MountSdCard() {
    if (mounted_) {
        return true;
    }

    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num = SDCARD_SPI_MOSI;
    bus_cfg.miso_io_num = SDCARD_SPI_MISO;
    bus_cfg.sclk_io_num = SDCARD_SPI_SCLK;
    bus_cfg.quadwp_io_num = GPIO_NUM_NC;
    bus_cfg.quadhd_io_num = GPIO_NUM_NC;
    bus_cfg.max_transfer_sz = 16 * 1024;
    esp_err_t err = spi_bus_initialize(static_cast<spi_host_device_t>(SDCARD_SPI_HOST),
                                       &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        snprintf(last_error_, sizeof(last_error_), "sd_bus=%s", esp_err_to_name(err));
        char line[96];
        int n = snprintf(line, sizeof(line), "# rec,sd_bus=%s\n", esp_err_to_name(err));
        if (n > 0 && n <= static_cast<int>(sizeof(line))) {
            sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
        }
        return false;
    }

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = static_cast<int>(SDCARD_SPI_HOST);
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = static_cast<spi_host_device_t>(SDCARD_SPI_HOST);
    slot_config.gpio_cs = SDCARD_SPI_CS;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = 4;
    mount_config.allocation_unit_size = 16 * 1024;
    mount_config.disk_status_check_enable = true;

    sdmmc_card_t* card = nullptr;
    {
        SpiBusGuard guard;
        err = esp_vfs_fat_sdspi_mount(SDCARD_MOUNT_POINT, &host, &slot_config,
                                      &mount_config, &card);
    }
    if (err != ESP_OK) {
        snprintf(last_error_, sizeof(last_error_), "sd_mount=%s", esp_err_to_name(err));
        char line[96];
        int n = snprintf(line, sizeof(line), "# rec,sd_mount=%s\n", esp_err_to_name(err));
        if (n > 0 && n <= static_cast<int>(sizeof(line))) {
            sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
        }
        return false;
    }

    mounted_ = true;
    const char* line = "# rec,sd_mount=ok\n";
    sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), strlen(line));
    return true;
}

bool AudioRecorder::CreateRecordDir() {
    int mkdir_ret;
    {
        SpiBusGuard guard;
        mkdir_ret = mkdir(AUDIO_RECORD_DIR, 0775);
    }
    if (mkdir_ret == 0 || errno == EEXIST) {
        const char* line = "# rec,mkdir=ok\n";
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), strlen(line));
        return true;
    }
    snprintf(last_error_, sizeof(last_error_), "mkdir errno=%d", errno);
    char line[96];
    int n = snprintf(line, sizeof(line), "# rec,mkdir_errno=%d\n", errno);
    if (n > 0 && n <= static_cast<int>(sizeof(line))) {
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
    }
    return false;
}

bool AudioRecorder::OpenNextFile(uint64_t now_us) {
    CloseFile();

    // FATFS is configured for 8.3 short names (CONFIG_FATFS_LFN_NONE), so the
    // stem before .wav must be <= 8 chars. "mic" + 5-digit index = 8 chars.
    snprintf(path_, sizeof(path_), AUDIO_RECORD_DIR "/mic%05lu.wav",
             static_cast<unsigned long>(file_index_++ % 100000UL));
    {
        SpiBusGuard guard;
        file_ = fopen(path_, "wb+");
    }
    if (!file_) {
        snprintf(last_error_, sizeof(last_error_), "open errno=%d", errno);
        char line[128];
        int n = snprintf(line, sizeof(line), "# rec,open_errno=%d,path=%s\n", errno, path_);
        if (n > 0 && n <= static_cast<int>(sizeof(line))) {
            sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
        }
        return false;
    }

    setvbuf(file_, io_buffer_, _IOFBF, sizeof(io_buffer_));
    data_bytes_ = 0;
    file_start_us_ = now_us;
    last_report_us_ = now_us;
    g_stats.Reset();
    {
        SpiBusGuard guard;
        if (!WriteWavHeader(file_, 0)) {
            CloseFile();
            return false;
        }
    }

    char line[160];
    int n = snprintf(line, sizeof(line), "# rec,file=%s,rate=%d,bits=%d,ch=%d\n",
                     path_, AUDIO_INPUT_SAMPLE_RATE, kBitsPerSample, kChannels);
    if (n > 0 && n <= static_cast<int>(sizeof(line))) {
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
    }
    return true;
}

void AudioRecorder::CloseFile() {
    if (!file_) {
        return;
    }
    const uint32_t wav_bytes = data_bytes_ > kMaxWavDataBytes
                                   ? kMaxWavDataBytes
                                   : static_cast<uint32_t>(data_bytes_);
    SpiBusGuard guard;
    fseek(file_, 0, SEEK_SET);
    WriteWavHeader(file_, wav_bytes);
    fflush(file_);
    fclose(file_);
    file_ = nullptr;
}

bool AudioRecorder::EmitStatus(uint64_t now_us) {
    if (now_us - last_report_us_ < kReportPeriodUs) {
        return true;
    }

    const uint32_t drop_now = audio_->DropCount();
    const uint32_t dropped = drop_now - last_drop_count_;
    last_drop_count_ = drop_now;

    uint32_t rms = 0;
    if (g_stats.samples > 0) {
        const double mean_sq = static_cast<double>(g_stats.sum_sq) / g_stats.samples;
        rms = static_cast<uint32_t>(sqrt(mean_sq));
    }

    char line[192];
    int n = snprintf(line, sizeof(line),
                     "# rec,sec=%lu,rms=%lu,peak=%lu,clipped=%lu,dropped=%lu,bytes=%lu,file=%s\n",
                     static_cast<unsigned long>((now_us - file_start_us_) / 1000000ULL),
                     static_cast<unsigned long>(rms),
                     static_cast<unsigned long>(g_stats.peak),
                     static_cast<unsigned long>(g_stats.clipped),
                     static_cast<unsigned long>(dropped),
                     static_cast<unsigned long>(data_bytes_ + 44),
                     path_);
    if (n > 0 && n <= static_cast<int>(sizeof(line))) {
        sink_->WriteFrame(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
    }

    g_stats.Reset();
    last_report_us_ = now_us;
    if (file_) {
        SpiBusGuard guard;
        fflush(file_);
    }
    return true;
}

bool AudioRecorder::MaybeRotateFile(uint64_t now_us) {
    if (!file_) {
        return OpenNextFile(now_us);
    }
    if ((now_us - file_start_us_) < kFilePeriodUs && data_bytes_ < kMaxWavDataBytes) {
        return true;
    }
    EmitStatus(now_us);
    return OpenNextFile(now_us);
}

void AudioRecorder::UpdateDisplaySnapshot(const AudioCapture::Frame& frame, uint32_t frame_peak) {
    for (int i = 0; i < AudioCapture::kSamplesPerFrame; ++i) {
        const uint32_t value = AbsSample(frame.pcm[i]);
        display_sum_sq_ += value * value;
        display_samples_++;
        if (value > display_peak_) {
            display_peak_ = value;
        }
        if (value >= 32760) {
            display_clipped_++;
        }
    }

    const uint32_t rms = display_samples_ > 0
                             ? static_cast<uint32_t>(sqrt(static_cast<double>(display_sum_sq_) /
                                                          display_samples_))
                             : 0;
    int16_t wave_value = static_cast<int16_t>(frame_peak > 32767 ? 32767 : frame_peak);

    portENTER_CRITICAL(&snapshot_lock_);
    for (int i = 0; i < kDisplayPointCount - 1; ++i) {
        snapshot_.waveform[i] = snapshot_.waveform[i + 1];
    }
    snapshot_.waveform[kDisplayPointCount - 1] = wave_value;
    snapshot_.rms = rms;
    snapshot_.peak = display_peak_;
    snapshot_.clipped = display_clipped_;
    snapshot_.dropped = audio_ ? audio_->DropCount() : 0;
    snapshot_.seconds = file_start_us_ > 0
                            ? static_cast<uint32_t>((esp_timer_get_time() - file_start_us_) / 1000000ULL)
                            : 0;
    snapshot_.recording = file_ != nullptr;
    portEXIT_CRITICAL(&snapshot_lock_);

    display_sum_sq_ = 0;
    display_samples_ = 0;
    display_peak_ = 0;
    display_clipped_ = 0;
}

bool AudioRecorder::WriteWavHeader(FILE* file, uint32_t data_bytes) {
    uint8_t header[44] = {};
    memcpy(header + 0, "RIFF", 4);
    PutLe32(header + 4, 36u + data_bytes);
    memcpy(header + 8, "WAVE", 4);
    memcpy(header + 12, "fmt ", 4);
    PutLe32(header + 16, 16);
    PutLe16(header + 20, 1);
    PutLe16(header + 22, kChannels);
    PutLe32(header + 24, AUDIO_INPUT_SAMPLE_RATE);
    PutLe32(header + 28, AUDIO_INPUT_SAMPLE_RATE * kChannels * kBytesPerSample);
    PutLe16(header + 32, kChannels * kBytesPerSample);
    PutLe16(header + 34, kBitsPerSample);
    memcpy(header + 36, "data", 4);
    PutLe32(header + 40, data_bytes);
    return fwrite(header, 1, sizeof(header), file) == sizeof(header);
}

uint32_t AudioRecorder::AbsSample(int16_t sample) {
    if (sample == INT16_MIN) {
        return 32768;
    }
    return sample < 0 ? static_cast<uint32_t>(-sample) : static_cast<uint32_t>(sample);
}

}  // namespace imu_sync
