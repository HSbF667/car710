/**
 * @file    controlLoop.c
 * @author  Hecate
 * @brief   循迹控制主循环 (传感器状态机→差速→速度PID闭环→电机, 2ms周期)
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
#include <stdio.h>
#include <stdbool.h>

static const char *TAG = "control";

/* 单轮控制状态: 把同一个轮子的 PID/滤波/历史/输出聚合, 左右对称复用 */
typedef struct {
    PID               pid;
    LowPassFilterData lpf;
    int16_t           prevCount;  /* 上次有效编码器增量, 尖峰过滤用 */
    int16_t           duty;       /* PID 输出占空比 (限幅后) */
    bool              enable;     /* 闭环使能 */
} WheelControl;

/* 单轮静态配置 (来自 commonDef.h 宏) */
typedef struct {
    bool  enable;
    float kp, ki, kd;
} WheelConfig;

enum { WHEEL_LEFT, WHEEL_RIGHT, WHEEL_COUNT };

static const WheelConfig wheelCfg[WHEEL_COUNT] = {
    {MOTOR_LEFT_ENABLE,  PID_LEFT_KP,  PID_LEFT_KI,  PID_LEFT_KD},   /* 左轮 */
    {MOTOR_RIGHT_ENABLE, PID_RIGHT_KP, PID_RIGHT_KI, PID_RIGHT_KD},  /* 右轮 */
};

static WheelControl      wheels[WHEEL_COUNT];
static TrackSensor       sensor;
static uint16_t          trackValues[TRACK_CHANNEL_COUNT];
static uint32_t          startupTick;
static LowPassFilterData diffLpf;

/* 光电管5位状态位图 → 差速值 (质心算法, 覆盖全部32种模式)
 * 每路传感器按偏离中心距离加权后取质心 (sum/count):
 *   s0(最左)权重-2, s1权重-1, s2权重0, s3权重+1, s4(最右)权重+2
 * 仅最外侧 (10000, centroid=-2.0) → SHARP; 两路外侧 (11000, centroid=-1.5) → FAR
 * 以此实现"仅最左 > 两左"的递减梯度, 避免多传感器冲淡纠偏力度
 * 全0脱线 → 延续并放大上次转向方向以主动搜寻轨迹 */
static int16_t trackSpeedFromState(uint8_t bits)
{
    static int16_t lastDiff = 0;

    int sum = 0, count = 0;
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        if (bits & (1 << (TRACK_CHANNEL_COUNT - 1 - i))) {
            sum += (i - 2);
            count++;
        }
    }

    if (count == 0) {
        /* 脱线: 沿上次方向放大转向, 主动搜寻轨迹 */
        if (lastDiff > 0)      return TRACK_DIFF_RIGHT_SHARP;
        else if (lastDiff < 0) return TRACK_DIFF_LEFT_SHARP;
        else                   return lastDiff;
    }

    float centroid = (float)sum / count;
    int16_t diff;

    if (centroid < -1.75f)           diff = TRACK_DIFF_LEFT_SHARP;   /* -2.00: s0 only */
    else if (centroid < -1.25f)      diff = TRACK_DIFF_LEFT_FAR;     /* -1.50: s0+s1 */
    else if (centroid < -0.75f)      diff = TRACK_DIFF_LEFT;         /* -1.00: s1/s0+s1+s2 */
    else if (centroid < -0.25f)      diff = TRACK_DIFF_LEFT_SLIGHT;  /* -0.50: s1+s2 */
    else if (centroid > 1.75f)       diff = TRACK_DIFF_RIGHT_SHARP;  /* +2.00: s4 only */
    else if (centroid > 1.25f)       diff = TRACK_DIFF_RIGHT_FAR;    /* +1.50: s3+s4 */
    else if (centroid > 0.75f)       diff = TRACK_DIFF_RIGHT;        /* +1.00: s3/s2+s3+s4 */
    else if (centroid > 0.25f)       diff = TRACK_DIFF_RIGHT_SLIGHT; /* +0.50: s2+s3 */
    else                             diff = TRACK_DIFF_CENTER;

    return lastDiff = diff;
}

/* 尖峰过滤: 增量突变超限则丢弃, 沿用上次值; 否则更新并返回 */
static int16_t spikeFilter(int16_t current, int16_t *prev)
{
    return absVal(current - *prev) > ENC_SPIKE_LIMIT ? *prev : (*prev = current);
}

/* 单轮测速: 尖峰过滤 + 低通滤波, 结果存入 w->lpf.filteredValue */
static void wheelMeasure(WheelControl *w, int16_t rawCount)
{
    int16_t filtered = spikeFilter(rawCount, &w->prevCount);
    lowPassFilter(&w->lpf, (float)filtered);
}

/* 单轮控制: PID 计算并限幅 → duty. 未使能恒0, 未激活时目标置0 */
static void wheelControl(WheelControl *w, float target, bool active)
{
    if (!w->enable) {
        w->duty = 0;
        return;
    }
    pidSetTarget(&w->pid, active ? target : 0.0f);
    pidProcess(&w->pid, w->lpf.filteredValue);
    w->pid.controlValue = range(w->pid.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
    w->duty = (int16_t)w->pid.controlValue;
}

/* 组 9-float JustFloat 帧: 5路施密特 + 左右目标 + 左右实测 */
static void buildDebugFrame(const float target[WHEEL_COUNT])
{
    float jf[9];
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        jf[i] = (float)sensor.state[i];
    jf[5] = target[WHEEL_LEFT];
    jf[6] = target[WHEEL_RIGHT];
    jf[7] = wheels[WHEEL_LEFT].lpf.filteredValue;
    jf[8] = wheels[WHEEL_RIGHT].lpf.filteredValue;
    debugSendFrame(jf, 9);
}

void controlInit(void)
{
    trackInit();
    trackSensorInit(&sensor);
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

    for (int i = 0; i < WHEEL_COUNT; i++) {
        pidInit(&wheels[i].pid, 0, 0.0f, wheelCfg[i].kp, wheelCfg[i].ki, wheelCfg[i].kd);
        lowPassFilterInit(&wheels[i].lpf, ENC_LPF_ALPHA);
        wheels[i].prevCount = 0;
        wheels[i].duty = 0;
        wheels[i].enable = wheelCfg[i].enable;
    }
    startupTick = 0;
    lowPassFilterInit(&diffLpf, TRACK_DIFF_LPF_ALPHA);

    ESP_LOGI(TAG, "init done, PID closed-loop, L=%d R=%d, delay %dms",
             wheels[WHEEL_LEFT].enable, wheels[WHEEL_RIGHT].enable, CTRL_STARTUP_DELAY * 2);
}

void controlProcess(void)
{
    /* 1. 采样光电管并数字化 */
    trackReadAll(trackValues);
    trackSensorProcess(&sensor, trackValues);

    /* 1.5 打印5路原始ADC值 (每DEBUG_SEND_INTERVAL次打印一次) */
    {
        static uint32_t printCnt = 0;
        if (++printCnt >= DEBUG_SEND_INTERVAL) {
            printCnt = 0;
            printf("ADC: %4u %4u %4u %4u %4u | bits: %02X | diff: %d\n",
                   trackValues[0], trackValues[1], trackValues[2],
                   trackValues[3], trackValues[4],
                   sensor.bits, trackSpeedFromState(sensor.bits));
        }
    }

    /* 2. 读编码器增量 → 逐轮尖峰过滤 + 低通滤波 */
    int16_t raw[WHEEL_COUNT] = {0, 0};
    encoderReadAndClear(&raw[WHEEL_LEFT], &raw[WHEEL_RIGHT]);
    for (int i = 0; i < WHEEL_COUNT; i++)
        wheelMeasure(&wheels[i], raw[i]);

    /* 3. 循迹差速 → LPF平滑 → 左右轮 PID 目标转速 (脉冲/2ms) */
    int16_t diff = trackSpeedFromState(sensor.bits);
    lowPassFilter(&diffLpf, (float)diff);
    float target[WHEEL_COUNT];
    target[WHEEL_LEFT]  = (float)(TRACK_BASE_SPEED + diffLpf.filteredValue / 2);
    target[WHEEL_RIGHT] = (float)(TRACK_BASE_SPEED - diffLpf.filteredValue / 2);

    /* 4. 启动延迟内目标置0, 延迟后激活闭环 */
    startupTick++;
    bool active = startupTick >= CTRL_STARTUP_DELAY;
    for (int i = 0; i < WHEEL_COUNT; i++)
        wheelControl(&wheels[i], target[i], active);

    /* 5. 输出 + 调试帧 */
    motorSet(wheels[WHEEL_LEFT].duty, wheels[WHEEL_RIGHT].duty);
    buildDebugFrame(target);
}
