/**
 * @file    schmitt.c
 * @author  Hecate
 * @brief   通用施密特触发器实现 (双阈值迟滞比较)
 * @date    20250718
 */
#include "schmitt.h"

void schmittInit(SchmittTrigger *obj, float upperThresh, float lowerThresh, uint8_t initState)
{
    if (initState > 1) initState = 0;

    if (upperThresh < lowerThresh)
    {
        obj->upperThreshold = lowerThresh;
        obj->lowerThreshold = upperThresh;
    }
    else
    {
        obj->upperThreshold = upperThresh;
        obj->lowerThreshold = lowerThresh;
    }

    obj->outputState = initState;
    obj->lastOutputState = initState;
    obj->lastInputValue = 0.0f;
}

void schmittProcess(SchmittTrigger *obj, float inputValue)
{
    obj->lastOutputState = obj->outputState;
    obj->lastInputValue = inputValue;

    obj->outputState = obj->outputState
        ? (inputValue <= obj->lowerThreshold ? 0 : 1)
        : (inputValue >= obj->upperThreshold ? 1 : 0);
}

void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh)
{
    if (upperThresh < lowerThresh)
    {
        obj->upperThreshold = lowerThresh;
        obj->lowerThreshold = upperThresh;
    }
    else if (upperThresh != lowerThresh)
    {
        obj->upperThreshold = upperThresh;
        obj->lowerThreshold = lowerThresh;
    }
}
