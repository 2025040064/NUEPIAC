#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H
#include "robot_types.h"
typedef enum { SERVO_PAN, SERVO_PITCH, SERVO_LEFT, SERVO_RIGHT, SERVO_COUNT } ServoId;
typedef RobotStatus (*ServoWrite)(ServoId id, float angle_deg);
void Servo_Init(ServoWrite write);
RobotStatus Servo_SetAngle(ServoId id, float angle_deg);
/* Per-channel mechanical limits and pulse mapping belong to the board adapter. */
#endif
