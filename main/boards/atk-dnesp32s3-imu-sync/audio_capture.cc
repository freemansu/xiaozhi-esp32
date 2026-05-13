#include "audio_capture.h"

#include <string.h>
#include <esp_timer.h>

namespace imu_sync {

namespace {
constexpr size_t kRingSlots = 8;
constexpr size_t kRingBytes = kRingSlots * sizeof(AudioCapture::Frame);

// Minimal ES8388 ADC-line-in init. Register values from ES8388 datasheet rev D
// "ADC single-ended input mode, no ALC bypass" reference flow.
constexpr uint8_t kEs8388Init[][2] = {
    {0x00, 0x80}, // reset
    {0x00, 0x00},
    {0x01, 0x58}, // master mode + analog enable
    {0x02, 0xF3}, // power management — DAC disabled, ADC on
    {0x03, 0x09}, // ADC LIN1 / RIN1 (line input)
    {0x04, 0x00}, // DAC powered down
    {0x09, 0x88}, // ADCCONTROL1: MIC PGA L/R = +24 dB (max). Bench-tune ADC digital volume (0x10/0x11) for additional boost if needed for quiet breathing sounds.
    {0x0A, 0x00},
    {0x0B, 0x02}, // ADCCONTROL3: ALC disabled (bit 7 = 0)
    {0x0C, 0x0C}, // I2S 16-bit, slave (ESP32 generates BCLK/WS)
    {0x0D, 0x02}, // ADC fs = MCLK/256
    {0x10, 0x00}, // ADC volume L = 0 dB
    {0x11, 0x00}, // ADC volume R = 0 dB
    {0x17, 0x18}, // DAC I2S 16-bit (not used)
    {0x1A, 0x00}, // DAC volume L
    {0x1B, 0x00}, // DAC volume R
    {0x27, 0xB8}, // ADC mixer = ADC input
    {0x2A, 0xB8},
    {0x2B, 0x80}, // DACCONTROL21: enable internal MCLK to ADC state machine
};
}  // namespace

AudioCapture::AudioCapture(i2c_master_bus_handle_t i2c_bus, uint8_t codec_addr,
                           const Pins& pins)
    : bus_(i2c_bus), codec_addr_(codec_addr), pins_(pins) {}

AudioCapture::~AudioCapture() {
    // Stop the worker first so it cannot reference rx_/ring_ after we free them.
    if (task_) { vTaskDelete(task_); task_ = nullptr; }
    if (rx_)   { i2s_channel_disable(rx_); i2s_del_channel(rx_); rx_ = nullptr; }
    if (ring_) { vStreamBufferDelete(ring_); ring_ = nullptr; }
    if (codec_dev_) { i2c_master_bus_rm_device(codec_dev_); codec_dev_ = nullptr; }
}

bool AudioCapture::InitEs8388() {
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = codec_addr_,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = 0,
        },
    };
    if (i2c_master_bus_add_device(bus_, &dcfg, &codec_dev_) != ESP_OK) return false;

    size_t i = 0;
    for (auto& r : kEs8388Init) {
        uint8_t pkt[2] = { r[0], r[1] };
        if (i2c_master_transmit(codec_dev_, pkt, 2, 100 / portTICK_PERIOD_MS) != ESP_OK) {
            return false;
        }
        // The first two entries are reset assert + clear at register 0x00.
        // The chip needs >1 ms between them or the clear is dropped while
        // the reset is still propagating internally.
        if (i == 0) vTaskDelay(pdMS_TO_TICKS(2));
        ++i;
    }
    return true;
}

bool AudioCapture::InitI2s(const Pins& pins) {
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.auto_clear = true;
    if (i2s_new_channel(&cc, /*tx*/ nullptr, &rx_) != ESP_OK) return false;

    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(kSampleRate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                       I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = pins.mclk,
            .bclk = pins.bclk,
            .ws   = pins.ws,
            .dout = GPIO_NUM_NC,
            .din  = pins.din,
            .invert_flags = {},
        },
    };
    sc.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    sc.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    if (i2s_channel_init_std_mode(rx_, &sc) != ESP_OK) return false;
    if (i2s_channel_enable(rx_) != ESP_OK) return false;
    return true;
}

bool AudioCapture::Start() {
    if (!InitEs8388()) return false;
    if (!InitI2s(pins_)) return false;

    ring_ = xStreamBufferCreate(kRingBytes, sizeof(Frame));
    if (!ring_) return false;

    return xTaskCreatePinnedToCore(&TaskTrampoline, "audio_cap",
                                   /*stack*/ 6144, this, /*prio*/ 7, &task_, /*core*/ 0)
           == pdPASS;
}

void AudioCapture::TaskTrampoline(void* arg) {
    static_cast<AudioCapture*>(arg)->Loop();
}

void AudioCapture::Loop() {
    for (;;) {
        Frame f{};
        size_t got = 0;
        // i2s_channel_read blocks until the full buffer is filled by DMA.
        esp_err_t err = i2s_channel_read(rx_, f.pcm, sizeof(f.pcm), &got,
                                         portMAX_DELAY);
        if (err != ESP_OK || got != sizeof(f.pcm)) {
            drop_count_++;
            // Rate-limit spinning when I2S is in a persistent error state.
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        f.ts_us = (uint64_t)esp_timer_get_time();
        f.seq   = seq_++;

        size_t sent = xStreamBufferSend(ring_, &f, sizeof(f), 0);
        if (sent != sizeof(f)) drop_count_++;
    }
}

bool AudioCapture::Pop(Frame* out, TickType_t timeout) {
    size_t got = xStreamBufferReceive(ring_, out, sizeof(Frame), timeout);
    return got == sizeof(Frame);
}

}  // namespace imu_sync
