/**
 * @file    lowPassFilter.c
 * @author  Hecate
 * @brief   一阶低通滤波器实现 (指数加权移动平均)
 * @date    20250319
 */
#include "lowPassFilter.h"

void lowPassFilterInit(LowPassFilterData *obj, float alpha)
{
    obj->alpha = alpha;
    obj->filteredValue = 0;
    obj->firstFlag = 1;
    obj->lastOutput = 0;
}

void lowPassFilter(LowPassFilterData *obj, const float value)
{
    if (obj->firstFlag == 1u)
    {
        obj->firstFlag = 0u;
        obj->lastOutput = value;
    }
    obj->filteredValue = obj->alpha * value + (1.0f - obj->alpha) * obj->lastOutput;
    obj->lastOutput = obj->filteredValue;
}
