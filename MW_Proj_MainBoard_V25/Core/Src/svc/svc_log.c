#include "svc/svc_log.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* 主板日志接口：
   若启用了 LOG_ENABLE，则默认通过 USART3(H1 调试口) 输出日志。 */

void LOG_Init(void)
{
}

void LOG_Printf(const char *fmt, ...)
{
#if LOG_ENABLE
  char buf[128];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof(buf)) n = (int)sizeof(buf);

#ifdef HAL_UART_MODULE_ENABLED
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)n, 50);
#else
  (void)buf;
#endif
#else
  (void)fmt;
#endif
}
