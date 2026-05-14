#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// Audio capture toggle. Set to 0 to suppress the audio pipeline entirely:
// ES8388/I2S are not initialized, no AUDIO frames are emitted, the receiver
// sees only IMU + STAT. Flip to 1 to re-enable.
#define AUDIO_CAPTURE_ENABLED   0

// LCD chart toggle. When enabled, the firmware initializes the onboard ST7789
// LCD and draws X/Y/Z acceleration curves with LVGL while UART streaming stays
// active.
#define IMU_LCD_CHART_ENABLED  1

// Audio (ES8388, I2S) — only consulted when AUDIO_CAPTURE_ENABLED == 1.
#define AUDIO_INPUT_SAMPLE_RATE 8000
#define AUDIO_FRAME_SAMPLES     80           // 10 ms @ 8 kHz — tuned for breathing-sound capture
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

#endif // _BOARD_CONFIG_H_
