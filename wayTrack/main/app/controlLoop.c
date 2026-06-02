/**
 * @file    controlLoop.c
 * @author  Hecate
 * @brief   循迹控制主循环 (传感器状态机→差速→速度PID闭环→电机, 2ms周期)
 * @date    20260602
 */
#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "lowPassFilter.h"
#include "PID.h"
#include "esp_log.h"

static const char *TAG = "control";

#if MOTOR_LEFT_ENABLE
static PID pidLeft;
#endif
#if MOTOR_RIGHT_ENABLE
static PID pidRight;
#endif

static TrackSensor sensor;
static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;
static uint32_t startupTick;

/* 光电管5位状态 → 差速值. 位图: [s0][s1][s2][s3][s4] (1=黑/在线)
 * 全0及未枚举状态 → 沿用上一次已知状态的差速, 直到回到已知状态 */
static int16_t trackSpeedFromState(const uint8_t state[TRACK_CHANNEL_COUNT])
{
    static int16_t lastDiff = 0;
    uint8_t bits = 0;
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        bits |= (uint8_t)(state[i] ? 1 : 0) << (4 - i);

    switch (bits) {
        case 0b00100: return lastDiff = TRACK_DIFF_CENTER;
        case 0b01100: return lastDiff = TRACK_DIFF_LEFT_SLIGHT;
        case 0b01000: return lastDiff = TRACK_DIFF_LEFT;
        case 0b10000: return lastDiff = TRACK_DIFF_LEFT_FAR;
        case 0b00110: return lastDiff = TRACK_DIFF_RIGHT_SLIGHT;
        case 0b00010: return lastDiff = TRACK_DIFF_RIGHT;
        case 0b00001: return lastDiff = TRACK_DIFF_RIGHT_FAR;
        default: return lastDiff;
    }
}

void controlInit(void)
{
    trackInit();
    trackSensorInit(&sensor);
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

#if MOTOR_LEFT_ENABLE
    pidInit(&pidLeft, 0, 0.0f, PID_LEFT_KP, PID_LEFT_KI, PID_LEFT_KD);
#endif
#if MOTOR_RIGHT_ENABLE
    pidInit(&pidRight, 0, 0.0f, PID_RIGHT_KP, PID_RIGHT_KI, PID_RIGHT_KD);
#endif

    lowPassFilterInit(&lpfLeft, ENC_LPF_ALPHA);
    lowPassFilterInit(&lpfRight, ENC_LPF_ALPHA);
    prevLeft = 0;
    prevRight = 0;
    startupTick = 0;

    ESP_LOGI(TAG, "init done, PID closed-loop, L=%d R=%d, delay %dms",
             MOTOR_LEFT_ENABLE, MOTOR_RIGHT_ENABLE, CTRL_STARTUP_DELAY * 2);
}

void controlProcess(void)
{
    trackReadAll(trackValues);
    trackSensorProcess(&sensor, trackValues);

    int16_t left = 0, right = 0;
    encoderReadAndClear(&left, &right);

    left  = absVal(left  - prevLeft)  > ENC_SPIKE_LIMIT ? prevLeft  : (prevLeft  = left);
    right = absVal(right - prevRight) > ENC_SPIKE_LIMIT ? prevRight : (prevRight = right);

    lowPassFilter(&lpfLeft, (float)left);
    lowPassFilter(&lpfRight, (float)right);

    /* 循迹差速 → 左右轮PID目标转速(脉冲/2ms) */
    int16_t diff = trackSpeedFromState(sensor.state);
    float leftTarget  = (float)(TRACK_BASE_SPEED + diff / 2);
    float rightTarget = (float)(TRACK_BASE_SPEED - diff / 2);

    startupTick++;
    bool active = startupTick >= CTRL_STARTUP_DELAY;
    int16_t leftDuty = 0, rightDuty = 0;

#if MOTOR_LEFT_ENABLE
    pidSetTarget(&pidLeft, active ? leftTarget : 0.0f);
    pidProcess(&pidLeft, lpfLeft.filteredValue);
    pidLeft.controlValue = range(pidLeft.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
    leftDuty = (int16_t)pidLeft.controlValue;
#endif
#if MOTOR_RIGHT_ENABLE
    pidSetTarget(&pidRight, active ? rightTarget : 0.0f);
    pidProcess(&pidRight, lpfRight.filteredValue);
    pidRight.controlValue = range(pidRight.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
    rightDuty = (int16_t)pidRight.controlValue;
#endif

    motorSet(leftDuty, rightDuty);

    float jfData[9];
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        jfData[i] = (float)sensor.state[i];   /* 5路施密特数字量 */
    jfData[5] = leftTarget;                   /* 左轮PID目标转速 */
    jfData[6] = rightTarget;                  /* 右轮PID目标转速 */
    jfData[7] = lpfLeft.filteredValue;        /* 左轮实际速度 */
    jfData[8] = lpfRight.filteredValue;       /* 右轮实际速度 */
    debugSendFrame(jfData, 9);
}

void controlSetSpeed(float leftTarget, float rightTarget)
{
#if MOTOR_LEFT_ENABLE
    pidSetTarget(&pidLeft, leftTarget);
#endif
#if MOTOR_RIGHT_ENABLE
    pidSetTarget(&pidRight, rightTarget);
#endif
}
