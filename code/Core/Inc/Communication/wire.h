#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
enum { MODE=1, STOP, HEARTBEAT, MOTION=16, TARGET, GIMBAL, COLLECT, INNER,
       JOG=32, MANUAL_SERVO, SIM_IR, CALIBRATE, STATE=128, EVENT, ACK, DIAGNOSTIC };
typedef struct { uint8_t type, len; uint16_t seq; uint8_t data[64]; } Frame;
typedef struct { uint8_t buf[73], used; uint32_t errors; } Parser;
static inline uint16_t get16(const uint8_t *p) {return p[0] | p[1]<<8;}
static inline void put16(uint8_t *p,uint16_t x) {p[0]=x; p[1]=x>>8;}
static inline void put32(uint8_t *p,uint32_t x) {put16(p,x);put16(p+2,x>>16);}
static inline bool newer(uint16_t a,uint16_t b) {return a!=b && (uint16_t)(a-b)<32768;}
uint16_t wire_crc(const uint8_t *p,size_t len);
size_t encode(const Frame *f,uint8_t *out);
bool feed(Parser *p,uint8_t byte,Frame *f);
