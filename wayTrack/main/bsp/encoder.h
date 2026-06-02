/**
 * @file    encoder.h
 * @author  Hecate
 * @brief   正交编码器测速接口 (PCNT 脉冲计数, 读取即清零)
 * @date    20260602
 */
#ifndef WAYTRACK_ENCODER_H_
#define WAYTRACK_ENCODER_H_

#include "commonDef.h"
#include <stdint.h>

void encoderInit(void);

void encoderReadAndClear(int16_t *left, int16_t *right);

#endif /* WAYTRACK_ENCODER_H_ */
