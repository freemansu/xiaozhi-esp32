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
