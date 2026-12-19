#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { ROBOT_OK, ROBOT_NOT_READY, ROBOT_ERROR } RobotStatus;
typedef struct { float left_mps, right_mps; } MotorSpeed;
typedef struct { uint32_t time_ms; float yaw_rad, gyro_z_rad_s; bool valid; } ImuSample;
typedef struct { uint32_t time_ms; int32_t counts; bool valid; } EncoderSample;
#endif
