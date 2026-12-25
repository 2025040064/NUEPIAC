#pragma once
#include <stdint.h>
#include <stdbool.h>
enum { IDLE, WAITING, RECHECK, CARRYING, RETRY, EXHAUSTED, RELEASED, UNAVAILABLE };
enum { IR_CLEAR, IR_BLOCKED, UNKNOWN };
typedef struct {
    uint16_t job,frame;
    uint8_t attempt,phase,inner,event,reason;
    bool received,started,closed;
    uint32_t start,sample;
} Collector;
bool collect_cmd(Collector *c,uint16_t job,uint8_t attempt,uint8_t action,uint32_t now);
bool inner_update(Collector *c,uint16_t job,uint8_t attempt,uint16_t frame,uint8_t state,uint32_t now);
void collect_tick(Collector *c,uint8_t ir,uint32_t now);
