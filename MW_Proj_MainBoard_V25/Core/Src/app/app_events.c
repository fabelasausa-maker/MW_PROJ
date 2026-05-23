#include "app/app_events.h"

#ifndef APPQ_DEPTH
#define APPQ_DEPTH 32u
#endif

static app_event_t q[APPQ_DEPTH];
static volatile uint8_t w = 0;
static volatile uint8_t r = 0;

void APPQ_Init(void){ w = r = 0; }

static uint8_t next(uint8_t v){ return (uint8_t)((uint8_t)(v + 1u) % APPQ_DEPTH); }

uint8_t APPQ_Count(void){
  uint8_t ww = w, rr = r;
  if(ww >= rr) return (uint8_t)(ww - rr);
  return (uint8_t)(APPQ_DEPTH - (rr - ww));
}

uint8_t APPQ_Push(app_event_t e){
  uint8_t n = next(w);
  if(n == r) return 0;
  q[w] = e;
  w = n;
  return 1;
}

uint8_t APPQ_Pop(app_event_t *e){
  if(r == w) return 0;
  *e = q[r];
  r = next(r);
  return 1;
}

uint8_t APPQ_Peek(app_event_t *e){
  if(r == w) return 0;
  *e = q[r];
  return 1;
}

void APPQ_Clear(void){ w = r = 0; }
