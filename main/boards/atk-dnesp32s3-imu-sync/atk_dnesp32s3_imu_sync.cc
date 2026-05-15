#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "audio_capture.h"
#include "audio_recorder.h"
#include "imu_capture.h"
#include "imu_chart.h"
#include "frame_muxer.h"
#include "qma6100p.h"
#include "uart_sink.h"

using namespace imu_sync;

static int silent_vprintf(const char*, va_list) { return 0; }

static void WriteComment(UartSink* sink, const char* text) {
    if (!sink || !text) {
        return;
    }
    sink->WriteFrame(reinterpret_cast<const uint8_t*>(text), strlen(text));
}

static i2c_master_bus_handle_t InitI2c() {
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
        .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = { .enable_internal_pullup = 1 },
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}

extern "C" void debug_app_main(void) {
    // Step 1: kill all logging so UART0 stays clean.
    esp_log_set_vprintf(&silent_vprintf);
    esp_log_level_set("*", ESP_LOG_NONE);

    // Step 2: bring up I2C0 (shared bus).
    i2c_master_bus_handle_t bus = InitI2c();

    // Step 3: UART sink.
    static UartSink sink(UART_SINK_PORT, UART_SINK_BAUD,
                         /*tx*/ GPIO_NUM_43, /*rx*/ GPIO_NUM_44,
                         UART_SINK_TX_BUF_BYTES);

    // Step 4: bring up QMA6100P.
    static Qma6100p imu(bus, QMA6100P_I2C_ADDR);
    if (!imu.VerifyChipId()) {
        WriteComment(&sink, "# imu,chip_id=fail\n");
        abort();   // Chip ID mismatch — no logging available; halt loudly via panic.
    }
    imu.SetRange(2);
    imu.SetOdr(IMU_SAMPLE_RATE_HZ);
    imu.PowerOn();

    // Step 5: bring up audio capture (configures ES8388 + I2S RX).
    // When AUDIO_CAPTURE_ENABLED == 0, skip codec/I2S init entirely.
#if AUDIO_CAPTURE_ENABLED
    static AudioCapture audio(bus, ES8388_I2C_ADDR,
        AudioCapture::Pins{
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DIN,
    });
    if (!audio.Start()) {
        WriteComment(&sink, "# audio,start=fail\n");
        abort();
    }
    AudioCapture* audio_ptr = &audio;

    // One-shot ES8388 register readback — verifies the init values actually
    // landed in the codec. Expected after our init: r02=00 r03=09 r04=C0
    // r08=00 r09=88 r0A=00 r0B=02 r0C=0C r0D=02 r2B=80. Drift from these is
    // why the WAV would be all zeros.
    {
        char probe[256];
        int n = snprintf(probe, sizeof(probe),
            "# es8388 r00=%02X r01=%02X r02=%02X r03=%02X r04=%02X "
            "r08=%02X r09=%02X r0A=%02X r0B=%02X r0C=%02X r0D=%02X "
            "r10=%02X r11=%02X r17=%02X r18=%02X r2B=%02X\n",
            audio.ReadCodecRegister(0x00), audio.ReadCodecRegister(0x01),
            audio.ReadCodecRegister(0x02), audio.ReadCodecRegister(0x03),
            audio.ReadCodecRegister(0x04), audio.ReadCodecRegister(0x08),
            audio.ReadCodecRegister(0x09), audio.ReadCodecRegister(0x0A),
            audio.ReadCodecRegister(0x0B), audio.ReadCodecRegister(0x0C),
            audio.ReadCodecRegister(0x0D), audio.ReadCodecRegister(0x10),
            audio.ReadCodecRegister(0x11), audio.ReadCodecRegister(0x17),
            audio.ReadCodecRegister(0x18), audio.ReadCodecRegister(0x2B));
        if (n > 0 && n <= static_cast<int>(sizeof(probe))) {
            sink.WriteFrame(reinterpret_cast<const uint8_t*>(probe),
                            static_cast<size_t>(n));
        }
    }
#else
    AudioCapture* audio_ptr = nullptr;
#endif

    AudioRecorder* recorder_ptr = nullptr;

    // Step 6: bring up IMU sampler task.
    static ImuCapture imu_cap(&imu, IMU_SAMPLE_RATE_HZ);
    if (!imu_cap.Start()) {
        WriteComment(&sink, "# imu_capture,start=fail\n");
        abort();
    }

    // Step 7: LCD chart. Initialize LCD before SD because both share SPI2.
#if IMU_LCD_CHART_ENABLED
    StartImuChart(bus, &imu_cap, nullptr);
#endif

    // Step 8: SD WAV recorder. It consumes AudioCapture frames directly, so
    // the muxer must not also drain the same stream buffer.
#if AUDIO_CAPTURE_ENABLED && AUDIO_SD_RECORD_ENABLED
    static AudioRecorder recorder(audio_ptr, &sink);
    const bool rec_ok = recorder.Start();
    recorder_ptr = &recorder;
    SetImuChartRecorder(recorder_ptr);
    if (!rec_ok) {
        char line[128];
        int n = snprintf(line, sizeof(line),
                         "# rec,start=fail,reason=%s,continue_without_recording\n",
                         recorder.LastError());
        if (n > 0 && n <= static_cast<int>(sizeof(line))) {
            sink.WriteFrame(reinterpret_cast<const uint8_t*>(line),
                            static_cast<size_t>(n));
        }
    }
#endif

    // Step 9: one-shot diagnostic probe — dump key QMA6100P registers as a
    // comment line so we can see why ReadSample() returns zeros. The Python
    // receiver/decoder both skip lines starting with '#'.
    {
        char probe[320];
        int n = snprintf(probe, sizeof(probe),
            "# probe id=%02X "
            "r01=%02X r02=%02X r03=%02X r04=%02X r05=%02X r06=%02X r07=%02X "
            "r08=%02X r09=%02X r0A=%02X r0B=%02X "
            "r0F=%02X r10=%02X r11=%02X r12=%02X r33=%02X r36=%02X "
            "r4A=%02X r56=%02X r5F=%02X\n",
            imu.ReadRegister(0x00),
            imu.ReadRegister(0x01), imu.ReadRegister(0x02),
            imu.ReadRegister(0x03), imu.ReadRegister(0x04),
            imu.ReadRegister(0x05), imu.ReadRegister(0x06),
            imu.ReadRegister(0x07), imu.ReadRegister(0x08),
            imu.ReadRegister(0x09), imu.ReadRegister(0x0A),
            imu.ReadRegister(0x0B),
            imu.ReadRegister(0x0F), imu.ReadRegister(0x10),
            imu.ReadRegister(0x11), imu.ReadRegister(0x12),
            imu.ReadRegister(0x33), imu.ReadRegister(0x36),
            imu.ReadRegister(0x4A), imu.ReadRegister(0x56),
            imu.ReadRegister(0x5F));
        if (n > 0 && n <= static_cast<int>(sizeof(probe))) {
            sink.WriteFrame(reinterpret_cast<const uint8_t*>(probe),
                            static_cast<size_t>(n));
        }
    }

#if AUDIO_CAPTURE_ENABLED && !AUDIO_SD_RECORD_ENABLED
    AudioCapture* mux_audio_ptr = audio_ptr;
#else
    AudioCapture* mux_audio_ptr = nullptr;
#endif

    // Step 10: muxer (audio_ptr may be nullptr — muxer degrades to IMU-only).
    static FrameMuxer muxer(mux_audio_ptr, &imu_cap, &sink);
    if (!muxer.Start()) abort();

    // Idle the main task; the three workers do everything.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
