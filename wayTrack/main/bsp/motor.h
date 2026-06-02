/**
 * @file    motor.h
 * @author  Hecate
 * @brief   AT8236 双路PWM电机驱动接口 (LEDC 反逻辑, 支持旋向翻转)
 * @date    20260602
 */
#ifndef WAYTRACK_MOTOR_H_
#define WAYTRACK_MOTOR_H_

#include "commonDef.h"
#include <stdint.h>

void motorInit(void);

void motorSet(int16_t left, int16_t right);

void motorStop(void);

#endif /* WAYTRACK_MOTOR_H_ */
