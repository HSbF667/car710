#ifndef _DEBUG_H_
#define _DEBUG_H_

#include <stdint.h>

void debugInit(void);

void debugLog(const char *fmt, ...);

/**
 * @brief JustFloat格式发送float数组 (二进制, NaN终止符)
 * @param data   float数组指针
 * @param count  元素个数
 * @note  帧格式: [4B*count] + [0x00 0x00 0x80 0x7F]
 */
void debugSendFrame(const float *data, uint8_t count);

#endif /* _DEBUG_H_ */
