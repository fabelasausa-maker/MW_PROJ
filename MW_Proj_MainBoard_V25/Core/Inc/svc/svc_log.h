#pragma once
#include <stdarg.h>

#ifdef __cplusplus
extern "C" {
#endif

// 编译期开关
#ifndef LOG_ENABLE
#define LOG_ENABLE 1
#endif

void LOG_Init(void);
void LOG_Printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif
