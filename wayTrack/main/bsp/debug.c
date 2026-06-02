/**
 * @file    debug.c
 * @author  Hecate
 * @brief   JustFloat 串口调试输出 (fwrite stdout VFS, 与 printf 同通道)
 * @date    20260602
 */
#include "debug.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "debug";

static const uint8_t jfTail[4] = {0x00, 0x00, 0x80, 0x7F};

void debugInit(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    ESP_LOGI(TAG, "init done (stdout VFS)");
}

void debugSendFrame(const float *data, uint8_t count)
{
    fwrite(data, sizeof(float), count, stdout);
    fwrite(jfTail, 1, sizeof(jfTail), stdout);
    fflush(stdout);
}
