#include "debug.h"
#include "esp_log.h"
#include "driver/uart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "debug";

#define DEBUG_UART_NUM     UART_NUM_0
#define DEBUG_TX_BUF_SIZE  256

void debugInit(void)
{
    ESP_LOGI(TAG, "init done");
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

void debugSendRaw(const uint16_t *values, uint8_t count)
{
    char line[128];
    int pos = 0;

    pos += snprintf(line + pos, sizeof(line) - pos, "ADC:");
    for (uint8_t i = 0; i < count; i++) {
        pos += snprintf(line + pos, sizeof(line) - pos,
                        "%s%u", i == 0 ? " " : ",", values[i]);
    }

    printf("%s\r\n", line);
    uart_write_bytes(DEBUG_UART_NUM, line, pos);
    uart_write_bytes(DEBUG_UART_NUM, "\r\n", 2);
}

void debugSendFrame(const char *label, const float *data, uint8_t count)
{
    /* 待Hecate填入: JustFloat二进制格式数据帧发送 */
    /* 参考格式: 0x00 0x00 0x80 0x7F 作为结束标记 */
    ESP_LOGI(TAG, "frame[%s] %d floats", label, count);
    for (uint8_t i = 0; i < count; i++) {
        ESP_LOGI(TAG, "  [%d] %.4f", i, data[i]);
    }
}
