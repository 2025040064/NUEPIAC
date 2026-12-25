#pragma once
#include "wire.h"
#include "gimbal.h"
#include "collector.h"
#include "odometry.h"
#include "robot_app.h"
#include "servo_control.h"
enum {OFF, AUTO_RUN, DEBUG_RUN, SIMULATE};
typedef struct {
    uint8_t mode,owner,ir,ir_mode;
    uint16_t drive_rev,rear_rev;
    bool calibrated;
    float track_m;
    Gimbal head;
    Collector claw;
    Pose pose;
    MotorSpeed target;
    uint32_t beat, jog_time, servo_time;
    uint16_t seq[2][40],target_id;
    uint8_t result[2][40];
    bool used[2][40],dependent,jog,manual[3],positioned[3];
    float angle[3];
    uint16_t fault;
} Vehicle;
void vehicle_init(Vehicle *v,MotorWrite motor,ServoWrite servo);
void disable_vehicle(Vehicle *v);
uint8_t command(Vehicle *v,int port,const Frame *f,uint32_t now);
void control(Vehicle *v,uint32_t now);
void state_frame(const Vehicle *v,Frame *f,ImuSample imu,EncoderSample enc,MotorSpeed speed,uint8_t valid);
