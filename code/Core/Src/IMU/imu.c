#include "imu.h"
static ImuRead input;
void Imu_Init(ImuRead read) { input = read; }
RobotStatus Imu_Read(ImuSample *sample) {
    if (!sample) return ROBOT_ERROR;
    *sample = (ImuSample){0};
    return input ? input(sample) : ROBOT_NOT_READY;
}
