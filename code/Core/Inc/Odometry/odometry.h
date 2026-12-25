#pragma once
#include "robot_types.h"
typedef struct {
    float x,y,last_yaw;
    int32_t last_count;
    bool valid;
} Pose;
typedef struct { ImuSample sample; uint32_t gyro_time; bool yaw,gyro; } DmData;
void dm_decode(DmData *d,const uint8_t data[8],uint32_t now);
void integrate(Pose *pose,ImuSample imu,EncoderSample enc,float meters_per_count);
int32_t encoder_delta(uint16_t current,uint16_t previous);
