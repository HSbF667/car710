#ifndef _COMMON_DEF_H_
#define _COMMON_DEF_H_

#include <stdint.h>
#include "hal/ledc_types.h"

/* ==================== 光电管(ADC) ==================== */
#define TRACK_CHANNEL_COUNT   5
#define TRACK_ADC_ATTEN       ADC_ATTEN_DB_12
#define TRACK_ADC_BITWIDTH    ADC_BITWIDTH_12

#define TRACK_PIN_1           27
#define TRACK_PIN_2           33
#define TRACK_PIN_3           32
#define TRACK_PIN_4           35
#define TRACK_PIN_5           34

/* ==================== 电机(1路方向GPIO + 1路速度PWM) ==================== */
/* 控制: IN1=方向(1正0反), IN2=速度PWM, 停=IN1低+IN2零 */
#define MOTOR_A_IN1           15    /* 方向 */
#define MOTOR_A_IN2           13    /* 速度PWM */
#define MOTOR_B_IN1           25    /* 方向 */
#define MOTOR_B_IN2           14    /* 速度PWM */

#define MOTOR_LEDC_TIMER      LEDC_TIMER_0
#define MOTOR_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_DUTY_RES   LEDC_TIMER_10_BIT
#define MOTOR_LEDC_FREQ       17000

/* ==================== LED ==================== */
#define LED_GPIO              22
#define LED_LEDC_CH           LEDC_CHANNEL_4

/* ==================== 误差计算 ==================== */
#define TRACK_ERROR_MIN       (-1000)
#define TRACK_ERROR_MAX       (+1000)

/* ==================== 数学宏 ==================== */
#define range(x, min, max)    ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#define absVal(x)             ((x) < 0 ? -(x) : (x))

/* ==================== Debug ==================== */
#define DEBUG_UART_NUM        UART_NUM_0
#define DEBUG_UART_TX         UART_PIN_NO_CHANGE
#define DEBUG_UART_BAUD       115200
#define DEBUG_SEND_INTERVAL   10    /* 每N次controlProcess发送一次 (10ms × 10 = 100ms) */

#endif /* _COMMON_DEF_H_ */
