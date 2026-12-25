#include "encoder.h"
static EncoderRead input;
void Encoder_Init(EncoderRead read) { input = read; }
RobotStatus Encoder_Read(EncoderSample *sample) {
    if (!sample) return ROBOT_ERROR;
    *sample = (EncoderSample){0};
    return input ? input(sample) : ROBOT_NOT_READY;
}
