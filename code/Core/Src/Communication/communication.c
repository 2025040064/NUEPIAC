#include "communication.h"
#include <math.h>
static MotionCommand latest;
static uint32_t received_ms;
static bool available;
void Comm_Init(void) { latest = (MotionCommand){0}; received_ms = 0; available = false; }
bool Comm_AcceptMotion(MotionCommand c, uint32_t now_ms) {
    if (!isfinite(c.linear_mps) || !isfinite(c.angular_rad_s)) return false;
    latest = c; received_ms = now_ms; available = true; return true;
}
bool Comm_GetMotion(uint32_t now_ms, uint32_t timeout_ms, MotionCommand *c) {
    if (!c) return false;
    *c = (MotionCommand){0};
    if (!available || (uint32_t)(now_ms - received_ms) >= timeout_ms) return false;
    *c = latest; return true;
}
