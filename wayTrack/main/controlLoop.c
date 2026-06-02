#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static uint32_t tick;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    tick = 0;
    motorStop();
    ESP_LOGI(TAG, "init done, encoder test mode");
}

void controlProcess(void)
{
    /* 每5ms读取编码器脉冲并清零 */
    int16_t encPulses = encoderReadAndClear();

    /* 读取 ADC (用于 debug 参考) */
    trackReadAll(trackValues);

    if (++tick % DEBUG_SEND_INTERVAL == 0) {
        float jfData[TRACK_CHANNEL_COUNT + 1];
        jfData[0] = (float)encPulses;
        for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
            jfData[1 + i] = (float)trackValues[i];
        }
        debugSendFrame(jfData, TRACK_CHANNEL_COUNT + 1);
    }

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
