#include "debug.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "commonDef.h"
#include <stdarg.h>
#include <stdio.h>

static const char *TAG = "debug";

static const uint8_t jfTail[4] = {0x00, 0x00, 0x80, 0x7F};

void debugInit(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);

    ESP_LOGI(TAG, "init done, UART%d", DEBUG_UART_NUM);
}

void debugLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    char buf[128];
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    ESP_LOGI(TAG, "%s", buf);
}

void debugSendFrame(const float *data, uint8_t count)
{
    uart_write_bytes(DEBUG_UART_NUM, (const char *)data, count * sizeof(float));
    uart_write_bytes(DEBUG_UART_NUM, (const char *)jfTail, sizeof(jfTail));
}
