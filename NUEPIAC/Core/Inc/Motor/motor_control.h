#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include "robot_types.h"
typedef RobotStatus (*MotorWrite)(const MotorSpeed *speed);
void Motor_Init(MotorWrite write);
RobotStatus Motor_SetSpeed(MotorSpeed speed);
RobotStatus Motor_Stop(void);
#endif
