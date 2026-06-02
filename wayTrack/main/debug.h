#ifndef _DEBUG_H_
#define _DEBUG_H_

#include <stdint.h>

void debugInit(void);

void debugLog(const char *fmt, ...);

void debugSendFrame(const char *label, const float *data, uint8_t count);

#endif /* _DEBUG_H_ */
