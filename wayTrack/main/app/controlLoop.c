/**
 * @file    controlLoop.c
 * @author  Hecate
 * @brief   2ms 循迹控制链路: 采样、估计偏差、速度闭环、电机输出
 * @date    20260602
 */
#include "controlLoop.h"
#include "commonDef.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "lowPassFilter.h"
#include "PID.h"
#include "esp_log.h"
#include <stdbool.h>

static const char *TAG = "control";

/* 每个轮子的运行态集中保存, 便于左右轮共用同一套处理函数 */
typedef struct {
    PID               pid;
    LowPassFilterData lpf;
    int16_t           prevCount;
    int16_t           duty;
    bool              enable;
} WheelControl;

typedef struct {
    bool  enable;
    float kp, ki, kd;
} WheelConfig;

enum {
    WHEEL_LEFT,
    WHEEL_RIGHT,
    WHEEL_COUNT,
};

enum {
    DBG_SENSOR_BASE = 0,
    DBG_TARGET_LEFT = 5,
    DBG_TARGET_RIGHT,
    DBG_SPEED_LEFT,
    DBG_SPEED_RIGHT,
    DBG_ADC_BASE,
    DBG_FRAME_LEN = 14,
};

static const WheelConfig wheelCfg[WHEEL_COUNT] = {
    {MOTOR_LEFT_ENABLE,  PID_LEFT_KP,  PID_LEFT_KI,  PID_LEFT_KD},   /* 左轮 */
    {MOTOR_RIGHT_ENABLE, PID_RIGHT_KP, PID_RIGHT_KI, PID_RIGHT_KD},  /* 右轮 */
};

static WheelControl wheels[WHEEL_COUNT];
static TrackSensor  sensor;
static uint16_t     trackValues[TRACK_CHANNEL_COUNT];
static uint32_t     startupTick;
static uint32_t     debugTick;

static int16_t recoveryDiff(int16_t lastDiff)
{
    if (lastDiff > 0) return TRACK_DIFF_RIGHT_SHARP;
    if (lastDiff < 0) return TRACK_DIFF_LEFT_SHARP;
    return TRACK_DIFF_CENTER;
}

static float sensorCentroid(uint8_t bits, int *hitCount)
{
    int weightedSum = 0;
    int hits = 0;

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        if (bits & (1 << (TRACK_CHANNEL_COUNT - 1 - i))) {
            weightedSum += i - 2;
            hits++;
        }
    }

    *hitCount = hits;
    return hits ? (float)weightedSum / hits : 0.0f;
}

static int16_t diffFromCentroid(float centroid)
{
    if (centroid < -1.75f) return TRACK_DIFF_LEFT_SHARP;
    if (centroid < -1.25f) return TRACK_DIFF_LEFT_FAR;
    if (centroid < -0.75f) return TRACK_DIFF_LEFT;
    if (centroid < -0.25f) return TRACK_DIFF_LEFT_SLIGHT;
    if (centroid >  1.75f) return TRACK_DIFF_RIGHT_SHARP;
    if (centroid >  1.25f) return TRACK_DIFF_RIGHT_FAR;
    if (centroid >  0.75f) return TRACK_DIFF_RIGHT;
    if (centroid >  0.25f) return TRACK_DIFF_RIGHT_SLIGHT;
    return TRACK_DIFF_CENTER;
}

/* 5位传感器状态先转为线位置质心, 再映射为左右轮差速量 */
static int16_t calcTrackDiff(uint8_t bits)
{
    static int16_t lastDiff = TRACK_DIFF_CENTER;

    int hitCount = 0;
    float centroid = sensorCentroid(bits, &hitCount);
    if (hitCount == 0) {
        return recoveryDiff(lastDiff);
    }

    lastDiff = diffFromCentroid(centroid);
    return lastDiff;
}

static int16_t spikeFilter(int16_t current, int16_t *prev)
{
    return absVal(current - *prev) > ENC_SPIKE_LIMIT ? *prev : (*prev = current);
}

static void wheelMeasure(WheelControl *w, int16_t rawCount)
{
    int16_t filtered = spikeFilter(rawCount, &w->prevCount);
    lowPassFilter(&w->lpf, (float)filtered);
}

static void wheelControl(WheelControl *w, float target)
{
    if (!w->enable) {
        w->duty = 0;
        return;
    }
    pidSetTarget(&w->pid, target);
    pidProcess(&w->pid, w->lpf.filteredValue);
    w->pid.controlValue = range(w->pid.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
    w->duty = (int16_t)w->pid.controlValue;
}

static void buildDebugFrame(const float target[WHEEL_COUNT])
{
    float jf[DBG_FRAME_LEN];

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        jf[DBG_SENSOR_BASE + i] = (float)sensor.state[i];

    jf[DBG_TARGET_LEFT] = target[WHEEL_LEFT];
    jf[DBG_TARGET_RIGHT] = target[WHEEL_RIGHT];
    jf[DBG_SPEED_LEFT] = wheels[WHEEL_LEFT].lpf.filteredValue;
    jf[DBG_SPEED_RIGHT] = wheels[WHEEL_RIGHT].lpf.filteredValue;

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        jf[DBG_ADC_BASE + i] = (float)trackValues[i];

    debugSendFrame(jf, DBG_FRAME_LEN);
}

static void updateTrackSensor(void)
{
    trackReadAll(trackValues);
    trackSensorProcess(&sensor, trackValues);
}

static void updateWheelSpeed(void)
{
    int16_t raw[WHEEL_COUNT] = {0, 0};

    encoderReadAndClear(&raw[WHEEL_LEFT], &raw[WHEEL_RIGHT]);
    for (int i = 0; i < WHEEL_COUNT; i++)
        wheelMeasure(&wheels[i], raw[i]);
}

static void makeWheelTargets(float target[WHEEL_COUNT])
{
    int16_t diff = calcTrackDiff(sensor.bits);

    target[WHEEL_LEFT] = (float)(TRACK_BASE_SPEED + diff / 2);
    target[WHEEL_RIGHT] = (float)(TRACK_BASE_SPEED - diff / 2);
}

static void applyStartupGate(float target[WHEEL_COUNT])
{
    startupTick++;
    if (startupTick >= CTRL_STARTUP_DELAY)
        return;

    for (int i = 0; i < WHEEL_COUNT; i++)
        target[i] = 0.0f;
}

static void closeSpeedLoop(const float target[WHEEL_COUNT])
{
    for (int i = 0; i < WHEEL_COUNT; i++)
        wheelControl(&wheels[i], target[i]);

    motorSet(wheels[WHEEL_LEFT].duty, wheels[WHEEL_RIGHT].duty);
}

static void sendDebugIfDue(const float target[WHEEL_COUNT])
{
    if (++debugTick < DEBUG_SEND_INTERVAL)
        return;

    debugTick = 0;
    buildDebugFrame(target);
}

void controlInit(void)
{
    debugInit();
    trackInit();
    trackSensorInit(&sensor);
    motorInit();
    encoderInit();
    motorStop();

    for (int i = 0; i < WHEEL_COUNT; i++) {
        pidInit(&wheels[i].pid, 0, 0.0f, wheelCfg[i].kp, wheelCfg[i].ki, wheelCfg[i].kd);
        lowPassFilterInit(&wheels[i].lpf, ENC_LPF_ALPHA);
        wheels[i].prevCount = 0;
        wheels[i].duty = 0;
        wheels[i].enable = wheelCfg[i].enable;
    }
    startupTick = 0;
    debugTick = DEBUG_SEND_INTERVAL - 1;

    ESP_LOGI(TAG, "init done, PID closed-loop, L=%d R=%d, delay %dms",
             wheels[WHEEL_LEFT].enable, wheels[WHEEL_RIGHT].enable, CTRL_STARTUP_DELAY * 2);
}

void controlProcess(void)
{
    float target[WHEEL_COUNT];

    updateTrackSensor();
    updateWheelSpeed();
    makeWheelTargets(target);
    applyStartupGate(target);
    closeSpeedLoop(target);
    sendDebugIfDue(target);
}
