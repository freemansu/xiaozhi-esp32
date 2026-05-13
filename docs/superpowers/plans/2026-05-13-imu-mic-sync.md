# IMU + Microphone Sync Acquisition — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a debug-only firmware variant of the xiaozhi-esp32 project that, on ATK-DNESP32S3, synchronously captures QMA6100P accelerometer (100 Hz, I2C) and ES8388 microphone (24 kHz / 16-bit mono, I2S) signals and streams them as binary frames over UART0 at 921600 bps. Voice-assistant logic is bypassed for this board variant.

**Architecture:** New board directory `atk-dnesp32s3-imu-sync` registers a Kconfig option; when selected, `main.cc` branches to a debug-firmware entry instead of `Application::Run()`. Three FreeRTOS tasks (`audio_task`, `imu_worker_task`, `muxer_task`) communicate via FreeRTOS stream/ringbuffers. Timestamps come from `esp_timer_get_time()` (µs monotonic). Frames are TLV-style with CRC16-CCITT. No tests (explicit user decision); manual bench smoke only.

**Tech Stack:** ESP-IDF v5 (`i2s_channel_*`, `i2c_master`, `esp_timer`, FreeRTOS), C++17, Python 3 for host-side decoder.

**Spec:** [docs/superpowers/specs/2026-05-13-imu-mic-sync-design.md](../specs/2026-05-13-imu-mic-sync-design.md)

---

## File Map

**New files:**
- `main/boards/atk-dnesp32s3-imu-sync/config.h`
- `main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc` — `extern "C" void debug_app_main()`
- `main/boards/atk-dnesp32s3-imu-sync/qma6100p.h` / `.cc`
- `main/boards/atk-dnesp32s3-imu-sync/audio_capture.h` / `.cc`
- `main/boards/atk-dnesp32s3-imu-sync/imu_capture.h` / `.cc`
- `main/boards/atk-dnesp32s3-imu-sync/frame_codec.h` / `.cc`
- `main/boards/atk-dnesp32s3-imu-sync/uart_sink.h` / `.cc`
- `main/boards/atk-dnesp32s3-imu-sync/frame_muxer.h` / `.cc`
- `sdkconfig.defaults.atk-dnesp32s3-imu-sync`
- `tools/imu_mic_decoder.py`
- `tools/README_imu_mic_sync.md`

**Modified files:**
- `main/Kconfig.projbuild` — add `BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC`
- `main/CMakeLists.txt` — add board branch + conditional source inclusion
- `main/main.cc` — branch to `debug_app_main()` when this board type is selected

---

## Task 1: Register the new board type (Kconfig + CMake skeleton)

**Files:**
- Modify: `main/Kconfig.projbuild` (insert after line 433, the existing `BOARD_TYPE_ATK_DNESP32S3` block)
- Modify: `main/CMakeLists.txt` (insert after the `atk-dnesp32s3` branch around line 584)
- Create: `main/boards/atk-dnesp32s3-imu-sync/config.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc`

- [ ] **Step 1: Add Kconfig option**

Edit `main/Kconfig.projbuild`. Find the line:

```
    config BOARD_TYPE_ATK_DNESP32S3
        bool "正点原子DNESP32S3开发板"
        depends on IDF_TARGET_ESP32S3
```

Insert **immediately after** it:

```
    config BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC
        bool "正点原子DNESP32S3 (IMU+Mic Sync 调试固件)"
        depends on IDF_TARGET_ESP32S3
        help
            Debug-only firmware variant. Streams synchronized
            QMA6100P + ES8388 microphone data as binary frames
            over UART0 @ 921600 bps. Voice-assistant logic is
            bypassed.
```

- [ ] **Step 2: Add CMake board branch**

Edit `main/CMakeLists.txt`. Find the block:

```
elseif(CONFIG_BOARD_TYPE_ATK_DNESP32S3)
    set(BOARD_TYPE "atk-dnesp32s3")
    set(BUILTIN_TEXT_FONT font_noto_basic_20_4)
    set(BUILTIN_ICON_FONT font_awesome_20_4)
    set(DEFAULT_EMOJI_COLLECTION noto-emoji_128)
```

Insert **immediately after** it:

```
elseif(CONFIG_BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC)
    set(BOARD_TYPE "atk-dnesp32s3-imu-sync")
    set(BUILTIN_TEXT_FONT font_noto_basic_20_4)
    set(BUILTIN_ICON_FONT font_awesome_20_4)
    set(DEFAULT_EMOJI_COLLECTION noto-emoji_128)
```

- [ ] **Step 3: Create board-local config header**

Create `main/boards/atk-dnesp32s3-imu-sync/config.h`:

```c
#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// Audio (ES8388, I2S)
#define AUDIO_INPUT_SAMPLE_RATE 24000
#define AUDIO_FRAME_SAMPLES     240          // 10 ms @ 24 kHz
#define AUDIO_I2S_GPIO_MCLK     GPIO_NUM_3
#define AUDIO_I2S_GPIO_WS       GPIO_NUM_9
#define AUDIO_I2S_GPIO_BCLK     GPIO_NUM_46
#define AUDIO_I2S_GPIO_DIN      GPIO_NUM_14
#define AUDIO_I2S_GPIO_DOUT     GPIO_NUM_10  // unused but configured for ES8388 master clk

// I2C0 — shared with ES8388 / XL9555 / QMA6100P
#define AUDIO_CODEC_I2C_SDA_PIN GPIO_NUM_41
#define AUDIO_CODEC_I2C_SCL_PIN GPIO_NUM_42
#define I2C_FREQ_HZ             400000
#define ES8388_I2C_ADDR         0x10
#define QMA6100P_I2C_ADDR       0x12

// IMU sample rate
#define IMU_SAMPLE_RATE_HZ      100

// UART output
#define UART_SINK_PORT          UART_NUM_0
#define UART_SINK_BAUD          921600
#define UART_SINK_TX_BUF_BYTES  8192

#endif // _BOARD_CONFIG_H_
```

- [ ] **Step 4: Create skeleton entry source**

Create `main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc`:

```cpp
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// Entry point invoked from main.cc when CONFIG_BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC=y.
// Wired up to actual capture pipeline in later tasks.
extern "C" void debug_app_main(void) {
    // Skeleton — replaced in Task 10.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
```

- [ ] **Step 5: Add the source to CMakeLists.txt**

Edit `main/CMakeLists.txt`. Search for the block that appends per-board sources — look for a pattern like `list(APPEND SOURCES "boards/${BOARD_TYPE}/...")`. Most boards in this project glob their board dir. Confirm by running:

```bash
grep -n "boards/\${BOARD_TYPE}" /root/Code/ai-partner/xiaozhi-esp32/main/CMakeLists.txt
```

If the build uses a glob pattern (e.g. `file(GLOB BOARD_SOURCES "boards/${BOARD_TYPE}/*.cc")`), no extra edit is needed — our `.cc` will be picked up automatically.

If it lists files explicitly, append after the per-board source list:

```cmake
list(APPEND SOURCES "boards/${BOARD_TYPE}/atk_dnesp32s3_imu_sync.cc")
```

- [ ] **Step 6: Branch main.cc to debug entry**

Edit `main/main.cc`. Replace the entire file with:

```cpp
#include <esp_log.h>
#include <esp_err.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "main"

#ifdef CONFIG_BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC

extern "C" void debug_app_main(void);

extern "C" void app_main(void) {
    debug_app_main();
}

#else

#include "application.h"

extern "C" void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    auto& app = Application::GetInstance();
    app.Initialize();
    app.Run();
}

#endif
```

- [ ] **Step 7: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py set-target esp32s3
idf.py menuconfig
# Navigate: Xiaozhi Assistant → Board Type → "正点原子DNESP32S3 (IMU+Mic Sync 调试固件)"
# Save and exit
idf.py build
```

Expected: `Project build complete.` No errors.

- [ ] **Step 8: Commit**

```bash
git add main/Kconfig.projbuild main/CMakeLists.txt main/main.cc \
        main/boards/atk-dnesp32s3-imu-sync/config.h \
        main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc
git commit -m "feat(imu-sync): scaffold atk-dnesp32s3-imu-sync board variant"
```

---

## Task 2: Silence ESP_LOG and bootloader chatter on UART0

**Files:**
- Create: `sdkconfig.defaults.atk-dnesp32s3-imu-sync`
- Modify: `main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc`

- [ ] **Step 1: Create per-board sdkconfig defaults**

Create `sdkconfig.defaults.atk-dnesp32s3-imu-sync`:

```
# Debug firmware that streams binary on UART0 — keep UART quiet
CONFIG_BOOTLOADER_LOG_LEVEL_NONE=y
CONFIG_BOOTLOADER_LOG_LEVEL=0
CONFIG_LOG_DEFAULT_LEVEL_NONE=y
CONFIG_LOG_DEFAULT_LEVEL=0
CONFIG_LOG_MAXIMUM_LEVEL=0
CONFIG_ESP_CONSOLE_NONE=y

# We talk to UART0 directly via uart_driver_install — disable IDF's console on it
# CONFIG_ESP_CONSOLE_UART_DEFAULT is intentionally unset

# Don't print boot rom messages where we can suppress
CONFIG_ESP_DEBUG_OCDAWARE=n
CONFIG_FREERTOS_UNICORE=n
```

- [ ] **Step 2: Add runtime log suppression in entry**

Replace the body of `debug_app_main` in `atk_dnesp32s3_imu_sync.cc` with:

```cpp
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdarg.h>

static int silent_vprintf(const char*, va_list) { return 0; }

extern "C" void debug_app_main(void) {
    // Belt-and-braces: even if sdkconfig didn't fully suppress logs, kill them now.
    esp_log_set_vprintf(&silent_vprintf);
    esp_log_level_set("*", ESP_LOG_NONE);

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: build succeeds. (Note: `sdkconfig.defaults.atk-dnesp32s3-imu-sync` is **not** auto-picked unless explicitly listed; the project already uses `sdkconfig.defaults` + `sdkconfig.defaults.esp32s3` chain. For now we rely on the runtime suppression. If you want bootloader silence, add `SDKCONFIG_DEFAULTS` env override when invoking idf.py, e.g. `SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32s3;sdkconfig.defaults.atk-dnesp32s3-imu-sync" idf.py build`.)

- [ ] **Step 4: Commit**

```bash
git add sdkconfig.defaults.atk-dnesp32s3-imu-sync \
        main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc
git commit -m "feat(imu-sync): suppress ESP_LOG and bootloader chatter"
```

---

## Task 3: Frame codec (CRC16 + binary encoder)

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/frame_codec.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/frame_codec.cc`

- [ ] **Step 1: Write frame_codec.h**

```cpp
#ifndef IMU_SYNC_FRAME_CODEC_H_
#define IMU_SYNC_FRAME_CODEC_H_

#include <stddef.h>
#include <stdint.h>

namespace imu_sync {

constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;

enum FrameType : uint8_t {
    kFrameAudio = 0x01,
    kFrameImu   = 0x02,
    kFrameStat  = 0xFF,
};

// Header(15) = SYNC(2) + TYPE(1) + LEN(2) + TS(8) + SEQ(2)
constexpr size_t kHeaderBytes = 15;
constexpr size_t kCrcBytes    = 2;
constexpr size_t kMaxPayload  = 480;  // AUDIO is the largest
constexpr size_t kMaxFrame    = kHeaderBytes + kMaxPayload + kCrcBytes; // 497

// CRC16-CCITT/FALSE: poly=0x1021, init=0xFFFF, no reflect, no xorout.
uint16_t Crc16Ccitt(const uint8_t* data, size_t len);

// Serialize a frame into `out` (capacity must be >= kMaxFrame).
// Returns total bytes written (always kHeaderBytes + payload_len + kCrcBytes).
// Asserts on payload_len > kMaxPayload.
size_t EncodeFrame(uint8_t* out, FrameType type, uint64_t ts_us, uint16_t seq,
                   const uint8_t* payload, uint16_t payload_len);

}  // namespace imu_sync

#endif  // IMU_SYNC_FRAME_CODEC_H_
```

- [ ] **Step 2: Write frame_codec.cc**

```cpp
#include "frame_codec.h"

#include <assert.h>
#include <string.h>

namespace imu_sync {

uint16_t Crc16Ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

static inline void put_u16_le(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static inline void put_u64_le(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i));
}

size_t EncodeFrame(uint8_t* out, FrameType type, uint64_t ts_us, uint16_t seq,
                   const uint8_t* payload, uint16_t payload_len) {
    assert(payload_len <= kMaxPayload);

    out[0] = kSync0;
    out[1] = kSync1;
    out[2] = (uint8_t)type;
    put_u16_le(&out[3], payload_len);
    put_u64_le(&out[5], ts_us);
    put_u16_le(&out[13], seq);

    if (payload_len > 0) {
        memcpy(&out[kHeaderBytes], payload, payload_len);
    }

    // CRC covers TYPE..PAYLOAD (start at &out[2], length = 1+2+8+2+payload_len)
    const size_t crc_span = 1 + 2 + 8 + 2 + payload_len;
    uint16_t crc = Crc16Ccitt(&out[2], crc_span);
    put_u16_le(&out[kHeaderBytes + payload_len], crc);

    return kHeaderBytes + payload_len + kCrcBytes;
}

}  // namespace imu_sync
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds (codec is compiled but unused).

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/frame_codec.h \
        main/boards/atk-dnesp32s3-imu-sync/frame_codec.cc
git commit -m "feat(imu-sync): add binary frame codec with CRC16-CCITT"
```

---

## Task 4: UART sink (UART0 binary writer)

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/uart_sink.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/uart_sink.cc`

- [ ] **Step 1: Write uart_sink.h**

```cpp
#ifndef IMU_SYNC_UART_SINK_H_
#define IMU_SYNC_UART_SINK_H_

#include <stddef.h>
#include <stdint.h>
#include <driver/uart.h>

namespace imu_sync {

class UartSink {
public:
    UartSink(uart_port_t port, int baud, gpio_num_t tx_pin, gpio_num_t rx_pin,
             size_t tx_buf_bytes);

    // Writes the whole frame or drops it (no half-frames). Returns true if accepted.
    bool WriteFrame(const uint8_t* data, size_t len);

    uint32_t DropCount() const { return drop_count_; }

private:
    uart_port_t port_;
    size_t      tx_buf_bytes_;
    uint32_t    drop_count_ = 0;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_UART_SINK_H_
```

- [ ] **Step 2: Write uart_sink.cc**

```cpp
#include "uart_sink.h"

#include <driver/uart.h>

namespace imu_sync {

UartSink::UartSink(uart_port_t port, int baud, gpio_num_t tx_pin, gpio_num_t rx_pin,
                   size_t tx_buf_bytes)
    : port_(port), tx_buf_bytes_(tx_buf_bytes) {

    uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };

    // RX buffer must be non-zero per IDF; we don't read, but allocate a small one.
    uart_driver_install(port_, /*rx_buf*/ 256, /*tx_buf*/ tx_buf_bytes, /*queue*/ 0,
                        /*queue_handle*/ nullptr, 0);
    uart_param_config(port_, &cfg);
    uart_set_pin(port_, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

bool UartSink::WriteFrame(const uint8_t* data, size_t len) {
    // Check available TX buffer room first; drop the whole frame if it won't fit.
    size_t free_size = 0;
    uart_get_tx_buffer_free_size(port_, &free_size);
    if (free_size < len) {
        drop_count_++;
        return false;
    }
    int written = uart_write_bytes(port_, (const char*)data, len);
    if (written != (int)len) {
        drop_count_++;
        return false;
    }
    return true;
}

}  // namespace imu_sync
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/uart_sink.h \
        main/boards/atk-dnesp32s3-imu-sync/uart_sink.cc
git commit -m "feat(imu-sync): add UART0 binary sink with drop-on-overflow"
```

---

## Task 5: QMA6100P driver

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/qma6100p.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/qma6100p.cc`

- [ ] **Step 1: Write qma6100p.h**

```cpp
#ifndef IMU_SYNC_QMA6100P_H_
#define IMU_SYNC_QMA6100P_H_

#include <stdint.h>
#include "boards/common/i2c_device.h"

namespace imu_sync {

class Qma6100p : public I2cDevice {
public:
    explicit Qma6100p(i2c_master_bus_handle_t bus, uint8_t addr = 0x12);

    struct Sample { int16_t ax, ay, az; };

    // Reads 6 bytes (X/Y/Z, little-endian 14-bit signed). Returns true on success.
    bool ReadSample(Sample* out);

    // Verifies chip id register returns expected value (0x90 per QMA6100P datasheet).
    bool VerifyChipId();

    // Configure full-scale range; arg is one of 2,4,8,16 (g). Returns true on success.
    bool SetRange(uint8_t g);

    // Configure ODR (output data rate). Common: 100Hz code = 0x05. See datasheet.
    bool SetOdr(uint16_t hz);

    // Power-on: takes device out of standby into normal mode.
    bool PowerOn();
};

}  // namespace imu_sync

#endif  // IMU_SYNC_QMA6100P_H_
```

- [ ] **Step 2: Write qma6100p.cc**

```cpp
#include "qma6100p.h"

#include <string.h>

namespace imu_sync {

namespace {
// QMA6100P registers (per QST datasheet rev 1.x — verify against the actual
// part on your board if you see incorrect IDs/ranges).
constexpr uint8_t kRegChipId   = 0x00;   // expected 0x90
constexpr uint8_t kRegAccData  = 0x01;   // 6 bytes: XL XH YL YH ZL ZH
constexpr uint8_t kRegRange    = 0x0F;   // FSR: 0x01=±2g, 0x02=±4g, 0x04=±8g, 0x08=±16g
constexpr uint8_t kRegBwOdr    = 0x10;   // ODR codes vary by part rev
constexpr uint8_t kRegPwrMode  = 0x11;   // 0x80 = MODE_BIT (active)
constexpr uint8_t kRegSoftRst  = 0x36;   // Write 0xB6 then 0x00 to reset
constexpr uint8_t kExpChipId   = 0x90;
}  // namespace

Qma6100p::Qma6100p(i2c_master_bus_handle_t bus, uint8_t addr)
    : I2cDevice(bus, addr) {
    // Soft reset on construction to guarantee a known state.
    WriteReg(kRegSoftRst, 0xB6);
    // Per datasheet wait ~5 ms after soft reset.
    vTaskDelay(pdMS_TO_TICKS(5));
    WriteReg(kRegSoftRst, 0x00);
    vTaskDelay(pdMS_TO_TICKS(5));
}

bool Qma6100p::VerifyChipId() {
    return ReadReg(kRegChipId) == kExpChipId;
}

bool Qma6100p::SetRange(uint8_t g) {
    uint8_t v;
    switch (g) {
        case 2:  v = 0x01; break;
        case 4:  v = 0x02; break;
        case 8:  v = 0x04; break;
        case 16: v = 0x08; break;
        default: return false;
    }
    WriteReg(kRegRange, v);
    return true;
}

bool Qma6100p::SetOdr(uint16_t hz) {
    // QMA6100P ODR code map (per datasheet): 100 Hz = 0x05; verify if a different
    // rate is requested.
    uint8_t code;
    switch (hz) {
        case 100: code = 0x05; break;
        case 200: code = 0x06; break;
        case 500: code = 0x07; break;
        default:  return false;
    }
    WriteReg(kRegBwOdr, code);
    return true;
}

bool Qma6100p::PowerOn() {
    WriteReg(kRegPwrMode, 0x80);
    vTaskDelay(pdMS_TO_TICKS(2));
    return true;
}

bool Qma6100p::ReadSample(Sample* out) {
    uint8_t buf[6] = {};
    ReadRegs(kRegAccData, buf, sizeof(buf));

    // 14-bit signed values, low 2 bits of LSB are status/new-data; mask them off
    // then sign-extend.
    auto unpack = [](uint8_t lo, uint8_t hi) -> int16_t {
        uint16_t raw = (uint16_t)hi << 8 | (uint16_t)(lo & 0xFC);
        int16_t v = (int16_t)raw;       // already two's complement at bit15
        return (int16_t)(v >> 2);       // arithmetic shift restores sign
    };

    out->ax = unpack(buf[0], buf[1]);
    out->ay = unpack(buf[2], buf[3]);
    out->az = unpack(buf[4], buf[5]);
    return true;
}

}  // namespace imu_sync
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/qma6100p.h \
        main/boards/atk-dnesp32s3-imu-sync/qma6100p.cc
git commit -m "feat(imu-sync): add QMA6100P I2C accelerometer driver"
```

---

## Task 6: ImuCapture (esp_timer + worker task + ringbuffer)

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/imu_capture.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/imu_capture.cc`

- [ ] **Step 1: Write imu_capture.h**

```cpp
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
};

}  // namespace imu_sync

#endif  // IMU_SYNC_IMU_CAPTURE_H_
```

- [ ] **Step 2: Write imu_capture.cc**

```cpp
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
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(self->worker_, &hpw);
    portYIELD_FROM_ISR(hpw);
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

        size_t sent = xStreamBufferSend(ring_, &f, sizeof(f), 0);
        if (sent != sizeof(f)) drop_count_++;
    }
}

bool ImuCapture::Pop(Frame* out, TickType_t timeout) {
    size_t got = xStreamBufferReceive(ring_, out, sizeof(Frame), timeout);
    return got == sizeof(Frame);
}

}  // namespace imu_sync
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/imu_capture.h \
        main/boards/atk-dnesp32s3-imu-sync/imu_capture.cc
git commit -m "feat(imu-sync): add timed IMU capture pipeline"
```

---

## Task 7: AudioCapture (ES8388 init + I2S RX task)

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/audio_capture.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/audio_capture.cc`

- [ ] **Step 1: Write audio_capture.h**

```cpp
#ifndef IMU_SYNC_AUDIO_CAPTURE_H_
#define IMU_SYNC_AUDIO_CAPTURE_H_

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/i2s_std.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

namespace imu_sync {

class AudioCapture {
public:
    struct Pins { gpio_num_t mclk, bclk, ws, din; };

    static constexpr int kSampleRate     = 24000;
    static constexpr int kSamplesPerFrame = 240;   // 10 ms

    struct Frame {
        uint64_t ts_us;
        uint16_t seq;
        int16_t  pcm[kSamplesPerFrame];
    };

    // i2c_bus is used to talk to ES8388 codec (address 0x10).
    AudioCapture(i2c_master_bus_handle_t i2c_bus, uint8_t codec_addr, const Pins& pins);
    ~AudioCapture();

    bool Start();
    bool Pop(Frame* out, TickType_t timeout);
    uint32_t DropCount() const { return drop_count_; }

private:
    static void TaskTrampoline(void* arg);
    void Loop();

    bool InitEs8388();
    bool InitI2s(const Pins& pins);

    i2c_master_bus_handle_t bus_;
    uint8_t                 codec_addr_;
    i2c_master_dev_handle_t codec_dev_ = nullptr;
    Pins                    pins_;
    i2s_chan_handle_t       rx_ = nullptr;
    StreamBufferHandle_t    ring_ = nullptr;
    TaskHandle_t            task_ = nullptr;
    uint16_t                seq_ = 0;
    uint32_t                drop_count_ = 0;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_AUDIO_CAPTURE_H_
```

- [ ] **Step 2: Write audio_capture.cc**

```cpp
#include "audio_capture.h"

#include <string.h>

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
    {0x09, 0x88}, // ADC PGA gain 0 dB
    {0x0A, 0x00},
    {0x0B, 0x82},
    {0x0C, 0x0C}, // I2S 16-bit, slave (ESP32 generates BCLK/WS)
    {0x0D, 0x02}, // ADC fs = MCLK/256
    {0x10, 0x00}, // ADC volume L = 0 dB
    {0x11, 0x00}, // ADC volume R = 0 dB
    {0x17, 0x18}, // DAC I2S 16-bit (not used)
    {0x1A, 0x00}, // DAC volume L
    {0x1B, 0x00}, // DAC volume R
    {0x27, 0xB8}, // ADC mixer = ADC input
    {0x2A, 0xB8},
};
}  // namespace

AudioCapture::AudioCapture(i2c_master_bus_handle_t i2c_bus, uint8_t codec_addr,
                           const Pins& pins)
    : bus_(i2c_bus), codec_addr_(codec_addr), pins_(pins) {}

AudioCapture::~AudioCapture() {
    if (rx_)  { i2s_channel_disable(rx_); i2s_del_channel(rx_); }
    if (task_) vTaskDelete(task_);
    if (ring_) vStreamBufferDelete(ring_);
    if (codec_dev_) i2c_master_bus_rm_device(codec_dev_);
}

bool AudioCapture::InitEs8388() {
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = codec_addr_,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {},
    };
    if (i2c_master_bus_add_device(bus_, &dcfg, &codec_dev_) != ESP_OK) return false;

    for (auto& r : kEs8388Init) {
        uint8_t pkt[2] = { r[0], r[1] };
        if (i2c_master_transmit(codec_dev_, pkt, 2, 100 / portTICK_PERIOD_MS) != ESP_OK) {
            return false;
        }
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
```

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/audio_capture.h \
        main/boards/atk-dnesp32s3-imu-sync/audio_capture.cc
git commit -m "feat(imu-sync): add ES8388/I2S audio capture pipeline"
```

---

## Task 8: FrameMuxer (sort two ringbuffers by ts_us, encode, push to UART)

**Files:**
- Create: `main/boards/atk-dnesp32s3-imu-sync/frame_muxer.h`
- Create: `main/boards/atk-dnesp32s3-imu-sync/frame_muxer.cc`

- [ ] **Step 1: Write frame_muxer.h**

```cpp
#ifndef IMU_SYNC_FRAME_MUXER_H_
#define IMU_SYNC_FRAME_MUXER_H_

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio_capture.h"
#include "imu_capture.h"
#include "uart_sink.h"

namespace imu_sync {

class FrameMuxer {
public:
    FrameMuxer(AudioCapture* a, ImuCapture* i, UartSink* sink);

    bool Start();

    uint32_t StatTickCount() const { return stat_ticks_; }

private:
    static void TaskTrampoline(void* arg);
    void Loop();

    void EmitAudio(const AudioCapture::Frame& f);
    void EmitImu(const ImuCapture::Frame& f);
    void EmitStat(uint64_t now_us);

    AudioCapture* audio_;
    ImuCapture*   imu_;
    UartSink*     sink_;
    TaskHandle_t  task_ = nullptr;
    uint16_t      stat_seq_ = 0;
    uint64_t      last_stat_us_ = 0;
    uint32_t      stat_ticks_ = 0;
};

}  // namespace imu_sync

#endif  // IMU_SYNC_FRAME_MUXER_H_
```

- [ ] **Step 2: Write frame_muxer.cc**

```cpp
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

    for (;;) {
        if (!have_a) have_a = audio_->Pop(&a, 0);
        if (!have_i) have_i = imu_->Pop(&i,   0);

        if (!have_a && !have_i) {
            // Nothing ready — block on whichever is more likely to arrive next.
            // Audio frames arrive every 10ms, IMU every 10ms too; just wait
            // a short slice on audio.
            have_a = audio_->Pop(&a, pdMS_TO_TICKS(5));
            // Loop back and re-check IMU.
            continue;
        }

        bool pick_audio;
        if (have_a && have_i) pick_audio = (a.ts_us <= i.ts_us);
        else                  pick_audio = have_a;

        if (pick_audio) { EmitAudio(a); have_a = false; }
        else            { EmitImu(i);   have_i = false; }

        const uint64_t now = (uint64_t)esp_timer_get_time();
        if (now - last_stat_us_ >= kStatPeriodUs) {
            EmitStat(now);
            last_stat_us_ = now;
            ++stat_ticks_;
        }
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
    uint32_t a_drop = audio_->DropCount();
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
```

Note: `DropCount()` returns a snapshot, not differentially. Counters are not
reset by the muxer — the decoder takes successive STAT frames and computes
deltas itself. This avoids needing thread-safe reset semantics in counters.
(Update spec note in your head: §7 "差分语义" is implemented on the decoder
side, not the firmware.)

- [ ] **Step 3: Build to verify**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
```

Expected: builds.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/frame_muxer.h \
        main/boards/atk-dnesp32s3-imu-sync/frame_muxer.cc
git commit -m "feat(imu-sync): add muxer task that orders audio/IMU frames"
```

---

## Task 9: Wire everything in `debug_app_main`

**Files:**
- Modify: `main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc`

- [ ] **Step 1: Replace the file body**

Replace the entire contents of
`main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc` with:

```cpp
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <stdarg.h>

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
        // Chip ID mismatch — halt loudly via fault (no logging available).
        abort();
    }
    imu.SetRange(2);
    imu.SetOdr(IMU_SAMPLE_RATE_HZ);
    imu.PowerOn();

    // Step 4: bring up audio capture (configures ES8388 + I2S RX).
    static AudioCapture audio(bus, ES8388_I2C_ADDR,
        AudioCapture::Pins{
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DIN,
        });
    if (!audio.Start()) abort();

    // Step 5: bring up IMU sampler task.
    static ImuCapture imu_cap(&imu, IMU_SAMPLE_RATE_HZ);
    if (!imu_cap.Start()) abort();

    // Step 6: UART sink.
    static UartSink sink(UART_SINK_PORT, UART_SINK_BAUD,
                         /*tx*/ GPIO_NUM_43, /*rx*/ GPIO_NUM_44,
                         UART_SINK_TX_BUF_BYTES);

    // Step 7: muxer.
    static FrameMuxer muxer(&audio, &imu_cap, &sink);
    if (!muxer.Start()) abort();

    // Idle the main task; the three workers do everything.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
```

(GPIO 43/44 are the standard ESP32-S3 UART0 TX/RX pads on most boards including
ATK-DNESP32S3 — verify on your board's schematic if your serial output is silent.)

- [ ] **Step 2: Build and check binary size**

```bash
cd /root/Code/ai-partner/xiaozhi-esp32
idf.py build
idf.py size
```

Expected: build succeeds. The binary still links `Application` etc. but they are unused; size will be larger than strictly necessary — acceptable for a debug firmware.

- [ ] **Step 3: Flash and bench-check**

```bash
idf.py -p /dev/ttyUSB0 flash
# Switch your serial terminal off the device, then capture:
python -c "
import serial,sys
s=serial.Serial('/dev/ttyUSB0', 921600, timeout=2)
with open('dump.bin','wb') as f:
    for _ in range(200):
        d=s.read(4096)
        if not d: break
        f.write(d)
        sys.stdout.write('.')
        sys.stdout.flush()
"
ls -lh dump.bin
```

Expected: `dump.bin` grows at ≈ 50 KB/s. A 60 s capture should be ≈ 3 MB.

- [ ] **Step 4: Commit**

```bash
git add main/boards/atk-dnesp32s3-imu-sync/atk_dnesp32s3_imu_sync.cc
git commit -m "feat(imu-sync): wire end-to-end debug pipeline in app_main"
```

---

## Task 10: Host-side decoder script

**Files:**
- Create: `tools/imu_mic_decoder.py`

- [ ] **Step 1: Write the decoder**

Create `tools/imu_mic_decoder.py`:

```python
#!/usr/bin/env python3
"""Decode an ATK-DNESP32S3 IMU+Mic Sync binary capture.

Usage:
    python imu_mic_decoder.py dump.bin --out out/

Produces:
    out/audio.wav  (24 kHz / 16-bit / mono)
    out/imu.csv    (ts_us, seq, ax, ay, az)
    out/stat.csv   (ts_us, audio_drop, imu_drop, uart_drop, uptime_ms)

Strategy: scan for the 2-byte sync 0xA5 0x5A; validate CRC16; skip 1 byte
and retry on failure. Out-of-order frames are sorted by ts_us at the end.
"""

import argparse
import csv
import os
import struct
import sys
import wave

SYNC0, SYNC1 = 0xA5, 0x5A
TYPE_AUDIO, TYPE_IMU, TYPE_STAT = 0x01, 0x02, 0xFF
HEADER_LEN, CRC_LEN = 15, 2
SAMPLE_RATE = 24000


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse(buf: bytes):
    audio, imu, stat = [], [], []
    i, n = 0, len(buf)
    bad = 0
    while i + HEADER_LEN + CRC_LEN <= n:
        if buf[i] != SYNC0 or buf[i + 1] != SYNC1:
            i += 1
            bad += 1
            continue
        ftype = buf[i + 2]
        plen = struct.unpack_from('<H', buf, i + 3)[0]
        if plen > 480 or i + HEADER_LEN + plen + CRC_LEN > n:
            i += 1
            bad += 1
            continue
        ts = struct.unpack_from('<Q', buf, i + 5)[0]
        seq = struct.unpack_from('<H', buf, i + 13)[0]
        payload = buf[i + HEADER_LEN: i + HEADER_LEN + plen]
        crc_got = struct.unpack_from('<H', buf, i + HEADER_LEN + plen)[0]
        crc_exp = crc16_ccitt(buf[i + 2: i + HEADER_LEN + plen])
        if crc_got != crc_exp:
            i += 1
            bad += 1
            continue
        if ftype == TYPE_AUDIO and plen == 480:
            samples = struct.unpack_from('<240h', payload, 0)
            audio.append((ts, seq, samples))
        elif ftype == TYPE_IMU and plen == 6:
            ax, ay, az = struct.unpack_from('<hhh', payload, 0)
            imu.append((ts, seq, ax, ay, az))
        elif ftype == TYPE_STAT and plen == 16:
            ad, idr, ud, up = struct.unpack_from('<IIII', payload, 0)
            stat.append((ts, ad, idr, ud, up))
        i += HEADER_LEN + plen + CRC_LEN
    return audio, imu, stat, bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('input')
    ap.add_argument('--out', default='out')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    with open(args.input, 'rb') as f:
        buf = f.read()

    audio, imu, stat, bad = parse(buf)
    audio.sort(key=lambda r: r[0])
    imu.sort(key=lambda r: r[0])

    print(f"audio frames: {len(audio)}  imu frames: {len(imu)}  "
          f"stat frames: {len(stat)}  bad bytes: {bad}")

    # WAV: concatenate PCM in ts order. Gaps are filled with silence based on
    # ts spacing vs nominal 10 ms / 240 samples.
    wav_path = os.path.join(args.out, 'audio.wav')
    with wave.open(wav_path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SAMPLE_RATE)
        prev_ts = None
        for ts, _seq, samples in audio:
            if prev_ts is not None:
                gap_us = ts - prev_ts - (240 * 1_000_000 // SAMPLE_RATE)
                if gap_us > 0:
                    silent = int(gap_us * SAMPLE_RATE / 1_000_000)
                    if silent > 0:
                        w.writeframes(b'\x00\x00' * silent)
            w.writeframes(struct.pack('<' + 'h' * 240, *samples))
            prev_ts = ts

    with open(os.path.join(args.out, 'imu.csv'), 'w', newline='') as f:
        c = csv.writer(f)
        c.writerow(['ts_us', 'seq', 'ax', 'ay', 'az'])
        c.writerows(imu)

    with open(os.path.join(args.out, 'stat.csv'), 'w', newline='') as f:
        c = csv.writer(f)
        c.writerow(['ts_us', 'audio_drop', 'imu_drop', 'uart_drop', 'uptime_ms'])
        c.writerows(stat)

    print(f"wrote {wav_path} + imu.csv + stat.csv")


if __name__ == '__main__':
    main()
```

- [ ] **Step 2: Make it executable and test parsing on the bench dump**

```bash
chmod +x tools/imu_mic_decoder.py
python3 tools/imu_mic_decoder.py dump.bin --out out/
```

Expected output (numbers will vary):

```
audio frames: 6000  imu frames: 6000  stat frames: 60  bad bytes: 12
wrote out/audio.wav + imu.csv + stat.csv
```

Open `out/audio.wav` in Audacity → should hear ambient noise / your voice if
you talked into the mic. Plot `out/imu.csv` in Python → z-axis static value
should be approximately `1g` in raw counts (`±16384` at the ±2g, 14-bit
unpacked range used in `qma6100p.cc`).

- [ ] **Step 3: Commit**

```bash
git add tools/imu_mic_decoder.py
git commit -m "feat(imu-sync): add host-side binary decoder script"
```

---

## Task 11: Operator README

**Files:**
- Create: `tools/README_imu_mic_sync.md`

- [ ] **Step 1: Write the operator doc**

```markdown
# IMU+Mic Sync — How to Run

## Build

```
idf.py set-target esp32s3
idf.py menuconfig    # Board Type → "正点原子DNESP32S3 (IMU+Mic Sync 调试固件)"
idf.py build
```

## Flash

```
idf.py -p /dev/ttyUSB0 flash
```

⚠️ This firmware **disables all logging**. After flashing, the serial port
will emit only binary data — your normal `idf.py monitor` will show garbage.

## Capture

```
python -c "
import serial
s=serial.Serial('/dev/ttyUSB0', 921600, timeout=2)
open('dump.bin','wb').write(b''.join(s.read(4096) for _ in range(2000)))
"
```

## Decode

```
python3 tools/imu_mic_decoder.py dump.bin --out out/
# → out/audio.wav, out/imu.csv, out/stat.csv
```

## Sanity checks

- `out/stat.csv`: all `*_drop` columns should be 0 after the first row.
- `out/audio.wav`: open in Audacity; you should hear room noise.
- `out/imu.csv`: static board → `az ≈ ±16384` (1 g in raw 14-bit counts).
- Tap the microphone: an audio RMS spike and an IMU `az` spike should appear
  within ~5 ms of each other when comparing timestamps in their respective CSVs.

## Reverting to voice-assistant firmware

```
idf.py menuconfig    # Board Type → revert to your normal board
idf.py build flash
```
```

- [ ] **Step 2: Commit**

```bash
git add tools/README_imu_mic_sync.md
git commit -m "docs(imu-sync): add operator runbook for capture + decode"
```

---

## Final smoke checklist

After all tasks above, verify on the bench:

1. `idf.py build` succeeds clean
2. `idf.py flash` succeeds
3. 60 s capture of binary stream → ~3 MB `dump.bin`
4. Decoder reports `audio frames ≈ 6000`, `imu frames ≈ 6000`, `bad bytes < 1%`
5. STAT frames show `*_drop = 0`
6. Tap test passes (audio peak ↔ IMU z peak within 5 ms)
