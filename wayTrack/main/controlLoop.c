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

    if (++tick % DEBUG_SEND_INTERVAL == 0) {
        float jfData[TRACK_CHANNEL_COUNT];
        for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
            jfData[i] = (float)trackValues[i];    /* 原始ADC值或mV值 */
        }
        debugSendFrame(jfData, TRACK_CHANNEL_COUNT);
    }

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
