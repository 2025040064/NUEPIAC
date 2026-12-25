#ifndef IMU_H
#define IMU_H
#include "robot_types.h"
typedef RobotStatus (*ImuRead)(ImuSample *sample);
void Imu_Init(ImuRead read);
RobotStatus Imu_Read(ImuSample *sample);
#endif
