#ifndef ENCODER_H
#define ENCODER_H
#include "robot_types.h"
typedef RobotStatus (*EncoderRead)(EncoderSample *sample);
void Encoder_Init(EncoderRead read);
RobotStatus Encoder_Read(EncoderSample *sample);
#endif
