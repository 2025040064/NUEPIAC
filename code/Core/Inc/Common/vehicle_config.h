#pragma once
// 标定后再打开实车自动模式。独立调试和模拟模式不依赖自动使能。
#define VEHICLE_CALIBRATED 0
#define IR_VERIFIED 0
#define IR_ACTIVE_LOW 1
#define DRIVE_LEFT 0
#define DRIVE_RIGHT 1
#define DRIVE_LEFT_SIGN 1
#define DRIVE_RIGHT_SIGN (-1)
#define TRACK_M 0.0f
#define MAX_SPEED_MPS 0.35f
#define DRIVE_DIAMETER_M 0.065f
#define DRIVE_COUNTS_REV 0
#define REAR_DIAMETER_M 0.050f
#define REAR_COUNTS_REV 0
#define REAR_SIGN 1
#define IMU_NODE_ID 1
#define IMU_REPLY_ID 0
#define IMU_SIGN 1
#define OLED_ADDRESS 0x3c
#define MOTOR_ADDRESS 0x51
#define MOTION_MS 150
#define CAMERA_MS 200
#define HEARTBEAT_MS 500
#define PAUSE_MS 300
#define RECHECK_MS 200
#define PAN_LIMIT 45.0f
#define TILT_LIMIT 20.0f
#define LOCAL_PAN 15.0f
#define LOCAL_TILT 10.0f
#define CLAW_OPEN 70.0f
#define CLAW_CLOSED 110.0f
#define SERVO_MID_US {1500, 1500, 1500}
#define SERVO_US_DEG {10.0f, 10.0f, 10.0f}
#define SERVO_LOW_US {1000, 1250, 1250}
#define SERVO_HIGH_US {2000, 1750, 1750}
