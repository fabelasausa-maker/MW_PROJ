#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

// 占位：模式 A/B 洗板流程子状态机。
// 后续：作为 ST_RUNNING 下的子状态机实现。

typedef struct {
  uint8_t dummy;
} wash_ctx_t;

void WASH_Init(wash_ctx_t *w);
void WASH_Tick10ms(wash_ctx_t *w);

#ifdef __cplusplus
}
#endif
