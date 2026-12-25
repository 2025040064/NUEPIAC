#ifndef ROBOT_APP_H
#define ROBOT_APP_H
#include "motor_control.h"
typedef struct { float track_width_m, max_wheel_mps; uint32_t command_timeout_ms; } RobotConfig;
void Robot_Init(RobotConfig config, MotorWrite motor_write);
void Robot_SetEnabled(bool enabled);
RobotStatus Robot_Step(uint32_t now_ms);
#endif
