#include "chassis.h"
#include "motor_control.h"
#include <math.h>
RobotStatus Chassis_Update(MotionCommand c, float width, float limit) {
    if (!isfinite(width) || width <= 0 || !isfinite(limit) || limit <= 0 ||
        !isfinite(c.linear_mps) || !isfinite(c.angular_rad_s)) { Motor_Stop(); return ROBOT_ERROR; }
    MotorSpeed s = { c.linear_mps - c.angular_rad_s * width * 0.5f,
                     c.linear_mps + c.angular_rad_s * width * 0.5f };
    if (!isfinite(s.left_mps) || !isfinite(s.right_mps)) { Motor_Stop(); return ROBOT_ERROR; }
    float peak = fmaxf(fabsf(s.left_mps), fabsf(s.right_mps));
    if (peak > limit) { s.left_mps *= limit / peak; s.right_mps *= limit / peak; }
    return Motor_SetSpeed(s);
}
