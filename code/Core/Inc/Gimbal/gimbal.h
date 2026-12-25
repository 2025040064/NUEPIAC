#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { HOLD, SCAN, TRACK, LOST, LOCAL, AIM, FROZEN } GimbalPhase;
typedef struct {float i, last;} AxisPid;
typedef struct {
    GimbalPhase phase;
    float pan,tilt,center[2],goal[2];
    AxisPid pid[2];
    uint32_t sample, change, step;
    uint16_t id,frame;
    uint8_t seen;
    bool active,have_frame;
    int direction;
} Gimbal;
void gimbal_mode(Gimbal *g,int mode,float pan,float tilt,uint32_t now);
bool gimbal_sample(Gimbal *g,uint16_t id,uint16_t frame,int status,int x,int y,uint32_t now);
void gimbal_tick(Gimbal *g,uint32_t now);
