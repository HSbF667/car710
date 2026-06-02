#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static uint32_t tick;

void controlInit(void)
{
    trackInit();
    motorInit();
    debugInit();
    tick = 0;
    ESP_LOGI(TAG, "init done");
}

void controlProcess(void)
{
    trackReadAll(trackValues);

    /* 每10×10ms=100ms发送一次原始值到上位机 */
    if (++tick % DEBUG_SEND_INTERVAL == 0) {
        debugSendRaw(trackValues, TRACK_CHANNEL_COUNT);
    }

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
