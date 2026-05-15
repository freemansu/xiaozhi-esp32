#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// Audio capture toggle. Set to 0 to suppress the audio pipeline entirely:
// ES8388/I2S are not initialized. Keep this enabled for SD WAV recording.
#define AUDIO_CAPTURE_ENABLED   1

// Record microphone PCM to /sdcard/audio/*.wav for offline cough/snore/bruxism
// analysis. UART still emits IMU CSV; recorder status lines start with '#'.
#define AUDIO_SD_RECORD_ENABLED 1

// LCD chart toggle. When enabled, the firmware initializes the onboard ST7789
// LCD and draws X/Y/Z acceleration curves with LVGL while UART streaming stays
// active.
#define IMU_LCD_CHART_ENABLED  1

// Audio (ES8388, I2S) — only consulted when AUDIO_CAPTURE_ENABLED == 1.
#define AUDIO_INPUT_SAMPLE_RATE 16000
#define AUDIO_FRAME_SAMPLES     160          // 10 ms @ 16 kHz
#define AUDIO_I2S_GPIO_MCLK     GPIO_NUM_3
#define AUDIO_I2S_GPIO_WS       GPIO_NUM_9
#define AUDIO_I2S_GPIO_BCLK     GPIO_NUM_46
#define AUDIO_I2S_GPIO_DIN      GPIO_NUM_14
#define AUDIO_I2S_GPIO_DOUT     GPIO_NUM_10  // unused but configured for ES8388 master clk

// SD card. ATK-DNESP32S3 uses SDSPI on the LCD SPI2 bus.
#define SDCARD_MOUNT_POINT      "/sdcard"
#define AUDIO_RECORD_DIR        SDCARD_MOUNT_POINT "/audio"
#define AUDIO_RECORD_SECONDS    60
#define SDCARD_SPI_HOST         SPI2_HOST
#define SDCARD_SPI_MOSI         GPIO_NUM_11
#define SDCARD_SPI_MISO         GPIO_NUM_13
#define SDCARD_SPI_SCLK         GPIO_NUM_12
#define SDCARD_SPI_CS           GPIO_NUM_2

// I2C0 — shared with ES8388 / XL9555 / QMA6100P
#define AUDIO_CODEC_I2C_SDA_PIN GPIO_NUM_41
#define AUDIO_CODEC_I2C_SCL_PIN GPIO_NUM_42
#define I2C_FREQ_HZ             400000
#define ES8388_I2C_ADDR         0x10
#define QMA6100P_I2C_ADDR       0x12

// LCD (ST7789 over SPI2, backlight/reset through XL9555)
#define LCD_SCLK_PIN            GPIO_NUM_12
#define LCD_MOSI_PIN            GPIO_NUM_11
#define LCD_MISO_PIN            GPIO_NUM_13
#define LCD_DC_PIN              GPIO_NUM_40
#define LCD_CS_PIN              GPIO_NUM_21
#define DISPLAY_WIDTH           320
#define DISPLAY_HEIGHT          240
#define DISPLAY_MIRROR_X        true
#define DISPLAY_MIRROR_Y        false
#define DISPLAY_SWAP_XY         true
#define DISPLAY_OFFSET_X        0
#define DISPLAY_OFFSET_Y        0
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT true
#define XL9555_I2C_ADDR         0x20

// IMU sample rate
#define IMU_SAMPLE_RATE_HZ      100

// UART output
#define UART_SINK_PORT          UART_NUM_0
#define UART_SINK_BAUD          115200
#define UART_SINK_TX_BUF_BYTES  8192

// IMU per-sample CSV output on UART. Disable temporarily when debugging audio
// so '# rec,...' status lines aren't lost in the 100 Hz IMU flood.
#define IMU_UART_EMIT_ENABLED   0

#endif // _BOARD_CONFIG_H_
