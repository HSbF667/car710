#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static int32_t encAccum;
static uint32_t tick;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    tick = 0;
    encAccum = 0;
    motorStop();
    ESP_LOGI(TAG, "init done, encoder test mode");
}

void controlProcess(void)
{
    encAccum += encoderReadAndClear();

    trackReadAll(trackValues);

    if (++tick >= DEBUG_SEND_INTERVAL) {
        float jfData[TRACK_CHANNEL_COUNT + 1];
        jfData[0] = (float)encAccum;
        for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
            jfData[1 + i] = (float)trackValues[i];
        }
        debugSendFrame(jfData, TRACK_CHANNEL_COUNT + 1);

        tick = 0;
        encAccum = 0;
    }

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
