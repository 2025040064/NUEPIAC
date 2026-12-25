#include "collector.h"
#include "wire.h"
#include "vehicle_config.h"

bool collect_cmd(Collector *c,uint16_t job,uint8_t attempt,uint8_t action,uint32_t now) {
    if(action>2 || attempt>3) return false;
    if(action==0) {
        c->phase=IDLE; c->event=0;
        return true;
    }
    if(action==2) {
        if(!c->started || job!=c->job || attempt!=c->attempt || !c->closed) return false;
        c->closed=false; c->phase=RELEASED; c->event=4;
        return true;
    }
    if(c->closed || c->phase==WAITING || c->phase==RECHECK) return false;
    if(c->started && job==c->job) {
        if(c->phase!=RETRY || attempt!=c->attempt+1) return false;
    } else if(attempt || (c->started && !newer(job,c->job))) return false;
    *c=(Collector){.job=job,.attempt=attempt,.started=true,.phase=WAITING,.start=now,.inner=UNKNOWN};
    return true;
}
bool inner_update(Collector *c,uint16_t job,uint8_t attempt,uint16_t frame,uint8_t state,uint32_t now) {
    if((c->phase!=WAITING && c->phase!=RECHECK) || c->job!=job || c->attempt!=attempt ||
       state>UNKNOWN || (c->received && !newer(frame,c->frame))) return false;
    c->inner=state; c->received=true; c->frame=frame; c->sample=now;
    return true;
}
void collect_tick(Collector *c,uint8_t ir,uint32_t now) {
    if(c->phase!=WAITING && c->phase!=RECHECK) return;
    uint32_t elapsed=now-c->start;
    if(c->phase==RECHECK && elapsed<RECHECK_MS) return;
    if(!c->received || now-c->sample>=CAMERA_MS || ir==UNKNOWN || c->inner==UNKNOWN) {
        if(elapsed>=RECHECK_MS+CAMERA_MS) {
            c->phase=UNAVAILABLE; c->event=5; c->reason=1;
        }
        return;
    }
    if(ir==IR_BLOCKED && c->inner==1) {
        c->closed=true; c->phase=CARRYING; c->event=1;
    } else if(c->phase==WAITING) {
        c->phase=RECHECK; c->start=now;
    } else {
        c->phase=c->attempt<3?RETRY:EXHAUSTED;
        c->event=c->attempt<3?2:3; c->reason=2;
    }
}
