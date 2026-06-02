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

/**
 * @brief 上电安全锁存: 把4路H桥引脚配为输出并拉低, 防止 LEDC 配置前电机乱转
 * @note  应在系统最早期(LEDC/其他初始化之前)调用
 */
void motorSafeLock(void);

void motorSet(int16_t left, int16_t right);

void motorStop(void);

#endif /* WAYTRACK_MOTOR_H_ */
