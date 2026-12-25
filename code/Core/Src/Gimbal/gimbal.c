#include "gimbal.h"
#include "vehicle_config.h"
#include "wire.h"
#include <math.h>

static float clip(float x,float limit) {
    return fmaxf(-limit,fminf(limit,x));
}
static float pid(AxisPid *p,int error,float dt,bool reset) {
    float e=error/1000.0f;
    if(fabsf(e)<0.025f) e=0;
    if(reset) *p=(AxisPid){.last=e};
    p->i=clip(p->i+e*dt,0.15f);
    float speed=75*e+8*p->i+0.8f*(e-p->last)/dt;
    p->last=e;
    return clip(speed,55)*dt;
}
void gimbal_mode(Gimbal *g,int mode,float pan,float tilt,uint32_t now) {
    *g=(Gimbal){.pan=g->pan,.tilt=g->tilt,.active=mode==1,
        .phase=mode==1?SCAN:mode==2?AIM:HOLD,.direction=1,
        .goal={clip(pan,PAN_LIMIT),clip(tilt,TILT_LIMIT)},.step=now,.sample=now};
}
bool gimbal_sample(Gimbal *g,uint16_t id,uint16_t frame,int status,int x,int y,uint32_t now) {
    if(!g->active || (g->have_frame && !newer(frame,g->frame))) return false;
    bool reset=g->phase!=TRACK || g->id!=id || now-g->sample>=CAMERA_MS;
    float dt=fminf(0.1f,fmaxf(0.01f,(now-g->sample)*0.001f));
    g->sample=now; g->have_frame=true; g->frame=frame; g->seen=status;
    if(!status) {
        if(g->phase==TRACK || g->phase==FROZEN) {
            g->phase=LOST; g->change=now;
            g->center[0]=g->pan; g->center[1]=g->tilt;
        }
        return true;
    }
    g->phase=TRACK; g->id=id;
    g->pan=clip(g->pan+pid(&g->pid[0],x,dt,reset),PAN_LIMIT);
    g->tilt=clip(g->tilt+pid(&g->pid[1],y,dt,reset),TILT_LIMIT);
    return true;
}
void gimbal_tick(Gimbal *g,uint32_t now) {
    uint32_t elapsed=now-g->step;
    if(g->active && now-g->sample>=CAMERA_MS) {
        g->phase=FROZEN; g->seen=0;
    }
    if(elapsed<20) return;
    g->step=now;
    float dt=fminf(elapsed,50)*0.001f;
    if(g->phase==AIM) {
        g->pan+=clip(g->goal[0]-g->pan,60*dt);
        g->tilt+=clip(g->goal[1]-g->tilt,60*dt);
    }
    if(g->phase==LOST && now-g->change>=PAUSE_MS) {
        g->phase=LOCAL; g->change=now;
    }
    if(g->phase==LOCAL) {
        float angle=(now-g->change)*0.002617994f;
        g->pan=clip(g->center[0]+LOCAL_PAN*sinf(angle),PAN_LIMIT);
        g->tilt=clip(g->center[1]+LOCAL_TILT*sinf(2*angle),TILT_LIMIT);
        if(now-g->change>=2400) g->phase=SCAN;
    }
    if(g->phase==SCAN && g->have_frame) {
        g->pan=clip(g->pan+g->direction*35*dt,PAN_LIMIT);
        if(fabsf(g->pan)>=PAN_LIMIT) {
            g->direction=-g->direction;
            g->goal[1]=g->goal[1]>=TILT_LIMIT?-TILT_LIMIT:g->goal[1]+TILT_LIMIT;
        }
        g->tilt+=clip(g->goal[1]-g->tilt,25*dt);
    }
}
