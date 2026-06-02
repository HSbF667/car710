#include "debug.h"
#include "esp_log.h"
#include <stdarg.h>
#include <stdio.h>

static const char *TAG = "debug";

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

void debugSendFrame(const char *label, const float *data, uint8_t count)
{
    /* 待Hecate填入: JustFloat格式数据帧发送 */
    /* 参考格式: 0x00 0x00 0x80 0x7F 作为结束标记 */
    ESP_LOGI(TAG, "frame[%s] %d floats", label, count);
    for (uint8_t i = 0; i < count; i++) {
        ESP_LOGI(TAG, "  [%d] %.4f", i, data[i]);
    }
}
