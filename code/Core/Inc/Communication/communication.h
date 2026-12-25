#ifndef COMMUNICATION_H
#define COMMUNICATION_H
#include "robot_types.h"
#include <stddef.h>
/* Call in task context after complete frame decoding and validation. */
typedef struct { float linear_mps, angular_rad_s; } MotionCommand;
void Comm_Init(void);
bool Comm_AcceptMotion(MotionCommand command, uint32_t now_ms);
bool Comm_GetMotion(uint32_t now_ms, uint32_t timeout_ms, MotionCommand *command);
/* Raw UART framing, CRC, DMA buffering and telemetry are pending protocol details. */
#endif
