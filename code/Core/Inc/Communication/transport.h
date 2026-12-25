#pragma once
#include "wire.h"
#include "cmsis_os2.h"
typedef struct {Frame frame; uint32_t arrived; uint8_t port;} Message;
bool transport_start(void);
void link_task(void *arg);
bool receive_message(Message *m);
void reply(int port,const Frame *f);
void transmit(int port,Frame *f);
void drain_replies(void);
void trip(uint16_t cause);
uint16_t take_trips(void);
unsigned pending_rx(void);
uint32_t bad_frames(void);
