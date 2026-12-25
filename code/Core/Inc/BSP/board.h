#pragma once
#include "vehicle.h"
#include "imu.h"
#include "encoder.h"
typedef struct {
    MotorSpeed speed;
    int32_t count[2];
    int16_t delta[2];
    bool connected, feedback, display;
    uint32_t failures, sample, write_time;
} DriveState;
bool board_start(void);
RobotStatus board_servo(ServoId id,float degrees);
void sample_board(uint32_t now,ImuSample *imu,EncoderSample *enc,uint8_t *ir);
bool drive_send(MotorSpeed speed);
bool drive_init(void);
bool drive_read(DriveState *state);
bool oled_step(const uint8_t status[4]);
