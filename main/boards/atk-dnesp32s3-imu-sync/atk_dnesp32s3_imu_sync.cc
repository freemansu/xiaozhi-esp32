#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <stdarg.h>
#include <stdlib.h>

#include "config.h"
#include "audio_capture.h"
#include "imu_capture.h"
#include "frame_muxer.h"
#include "qma6100p.h"
#include "uart_sink.h"

using namespace imu_sync;

static int silent_vprintf(const char*, va_list) { return 0; }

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

    // Step 3: bring up QMA6100P.
    static Qma6100p imu(bus, QMA6100P_I2C_ADDR);
    if (!imu.VerifyChipId()) {
        abort();   // Chip ID mismatch — no logging available; halt loudly via panic.
    }
    imu.SetRange(2);
    imu.SetOdr(IMU_SAMPLE_RATE_HZ);
    imu.PowerOn();

    // Step 4: bring up audio capture (configures ES8388 + I2S RX).
    // When AUDIO_CAPTURE_ENABLED == 0, skip codec/I2S init entirely.
#if AUDIO_CAPTURE_ENABLED
    static AudioCapture audio(bus, ES8388_I2C_ADDR,
        AudioCapture::Pins{
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DIN,
        });
    if (!audio.Start()) abort();
    AudioCapture* audio_ptr = &audio;
#else
    AudioCapture* audio_ptr = nullptr;
#endif

    // Step 5: bring up IMU sampler task.
    static ImuCapture imu_cap(&imu, IMU_SAMPLE_RATE_HZ);
    if (!imu_cap.Start()) abort();

    // Step 6: UART sink.
    static UartSink sink(UART_SINK_PORT, UART_SINK_BAUD,
                         /*tx*/ GPIO_NUM_43, /*rx*/ GPIO_NUM_44,
                         UART_SINK_TX_BUF_BYTES);

    // Step 7: muxer (audio_ptr may be nullptr — muxer degrades to IMU-only).
    static FrameMuxer muxer(audio_ptr, &imu_cap, &sink);
    if (!muxer.Start()) abort();

    // Idle the main task; the three workers do everything.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
