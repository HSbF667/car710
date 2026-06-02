#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    motorStop();
    ESP_LOGI(TAG, "init done, encoder test 10ms");
}

void controlProcess(void)
{
    int16_t leftPulses = 0, rightPulses = 0;
    encoderReadAndClear(&leftPulses, &rightPulses);

    float jfData[2];
    jfData[0] = (float)leftPulses;
    jfData[1] = (float)rightPulses;
    debugSendFrame(jfData, 2);

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
