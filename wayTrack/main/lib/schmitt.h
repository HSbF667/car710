/**
 * @file    schmitt.h
 * @author  Hecate
 * @brief   通用施密特触发器 (双阈值迟滞比较, 模拟量→数字量)
 * @date    20250718
 */
#ifndef WAYTRACK_SCHMITT_H_
#define WAYTRACK_SCHMITT_H_

#include <stdint.h>

typedef struct
{
    float upperThreshold;
    float lowerThreshold;
    uint8_t outputState;
    uint8_t lastOutputState;
    float lastInputValue;
} SchmittTrigger;

void schmittInit(SchmittTrigger *obj, float upperThresh, float lowerThresh, uint8_t initState);

void schmittProcess(SchmittTrigger *obj, float inputValue);

void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh);

#endif /* WAYTRACK_SCHMITT_H_ */
