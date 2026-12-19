#include "servo_control.h"
#include <math.h>
static ServoWrite output;
void Servo_Init(ServoWrite write) { output = write; }
RobotStatus Servo_SetAngle(ServoId id, float angle) {
    if ((unsigned)id >= SERVO_COUNT || !isfinite(angle) || angle < 0 || angle > 180) return ROBOT_ERROR;
    return output ? output(id, angle) : ROBOT_NOT_READY;
}
