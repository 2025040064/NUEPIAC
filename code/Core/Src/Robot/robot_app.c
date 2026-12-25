#include "robot_app.h"
#include "communication.h"
#include "chassis.h"
static RobotConfig cfg;
static bool enabled;
void Robot_Init(RobotConfig config, MotorWrite write) {
    cfg = config; enabled = false; Comm_Init(); Motor_Init(write); Motor_Stop();
}
void Robot_SetEnabled(bool value) {
    enabled = value; Comm_Init();
    if (!enabled) Motor_Stop();
}
RobotStatus Robot_Step(uint32_t now_ms) {
    MotionCommand c;
    if (!enabled || !cfg.command_timeout_ms || !Comm_GetMotion(now_ms, cfg.command_timeout_ms, &c)) return Motor_Stop();
    return Chassis_Update(c, cfg.track_width_m, cfg.max_wheel_mps);
}
