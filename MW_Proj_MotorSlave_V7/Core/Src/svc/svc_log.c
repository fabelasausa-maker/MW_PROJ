/* 历史占位文件：当前从板上的日志接口被编译为空操作，仅用于保留调用入口。 */

#include "svc/svc_log.h"
void LOG_Init(void){}
void LOG_Printf(const char *fmt, ...){(void)fmt;}
