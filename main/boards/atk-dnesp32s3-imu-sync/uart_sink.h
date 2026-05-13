#ifndef IMU_SYNC_UART_SINK_H_
#define IMU_SYNC_UART_SINK_H_

#include <stddef.h>
#include <stdint.h>
#include <driver/gpio.h>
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
