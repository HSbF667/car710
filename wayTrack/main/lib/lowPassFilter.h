/**
 * @file    lowPassFilter.h
 * @author  Hecate
 * @brief   一阶低通滤波器 (指数加权移动平均)
 * @date    20250319
 */
#ifndef WAYTRACK_LOW_PASS_FILTER_H_
#define WAYTRACK_LOW_PASS_FILTER_H_

#include <stdint.h>

typedef struct
{
    float alpha;
    float lastOutput;
    float filteredValue;
    uint8_t firstFlag;
} LowPassFilterData;

void lowPassFilterInit(LowPassFilterData *obj, float alpha);

void lowPassFilter(LowPassFilterData *obj, const float value);

#endif /* WAYTRACK_LOW_PASS_FILTER_H_ */
