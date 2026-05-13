#include "uart_sink.h"

#include <driver/uart.h>
#include <esp_err.h>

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

    // Configure hardware first, then install driver + ISR, then set pins.
    ESP_ERROR_CHECK(uart_param_config(port_, &cfg));
    // RX buffer must be > UART_HW_FIFO_LEN per IDF assertion; we don't read.
    ESP_ERROR_CHECK(uart_driver_install(port_, /*rx_buf*/ 256, /*tx_buf*/ tx_buf_bytes,
                                        /*queue*/ 0, /*queue_handle*/ nullptr, 0));
    ESP_ERROR_CHECK(uart_set_pin(port_, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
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
