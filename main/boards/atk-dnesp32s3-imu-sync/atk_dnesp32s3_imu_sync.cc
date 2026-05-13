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
