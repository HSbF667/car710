/**
 * @file    debug.c
 * @author  Hecate
 * @brief   JustFloat 调试帧输出, 复用 stdout VFS 串口通道
 * @date    20260602
 */
#include "debug.h"
#include "esp_log.h"
#include <stdio.h>

enum { JF_TAIL_LEN = 4 };

static const uint8_t justFloatTail[JF_TAIL_LEN] = {0x00, 0x00, 0x80, 0x7F};

void debugInit(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    esp_log_level_set("*", ESP_LOG_NONE);
}

void debugSendFrame(const float *data, uint8_t count)
{
    fwrite(data, sizeof(float), count, stdout);
    fwrite(justFloatTail, 1, sizeof(justFloatTail), stdout);
    fflush(stdout);
}
