#include "motor_control.h"
#include <math.h>
static MotorWrite output;
void Motor_Init(MotorWrite write) { output = write; }
RobotStatus Motor_SetSpeed(MotorSpeed speed) {
    if (!isfinite(speed.left_mps) || !isfinite(speed.right_mps)) return ROBOT_ERROR;
    return output ? output(&speed) : ROBOT_NOT_READY;
}
RobotStatus Motor_Stop(void) { return Motor_SetSpeed((MotorSpeed){0}); }
