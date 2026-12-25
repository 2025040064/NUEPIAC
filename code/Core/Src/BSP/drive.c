#include "board.h"
#include "vehicle_config.h"
#include "i2c.h"
#include "cmsis_os2.h"
#include <math.h>
_Static_assert(DRIVE_LEFT<4 && DRIVE_RIGHT<4 && DRIVE_LEFT!=DRIVE_RIGHT,"Invalid motor assignment");
static bool send_bytes(uint8_t *bytes,int n) {
    return HAL_I2C_Master_Transmit(&hi2c1,MOTOR_ADDRESS<<1,bytes,n,4)==HAL_OK;
}
static int8_t units(float speed) {
    if(!isfinite(speed)) return 0;
    return (int8_t)lroundf(100*fminf(1,fmaxf(-1,speed)));
}
bool drive_send(MotorSpeed s) {
    uint8_t b[5]={6,0,0,0,0};
    b[1+DRIVE_LEFT]=units(s.left_mps*DRIVE_LEFT_SIGN);
    b[1+DRIVE_RIGHT]=units(s.right_mps*DRIVE_RIGHT_SIGN);
    return send_bytes(b,sizeof b);
}
bool drive_init(void) {
    uint8_t type[]={3,0}, polarity[]={4,0};
    if(!drive_send((MotorSpeed){0}) || !send_bytes(type,2)) return false;
    osDelay(20);
    if(!send_bytes(polarity,2)) return false;
    osDelay(20);
    return drive_send((MotorSpeed){0});
}
// Match the board's 2 ms register selection delay. Poll one bank per slot.
bool drive_read(DriveState *s) {
    static uint8_t reg=2;
    uint8_t data[16];
    if(!send_bytes(&reg,1)) return false;
    osDelay(2);
    if(HAL_I2C_Master_Receive(&hi2c1,MOTOR_ADDRESS<<1,data,reg==1?16:8,5)!=HAL_OK) return false;
    int channels[]={DRIVE_LEFT,DRIVE_RIGHT},signs[]={DRIVE_LEFT_SIGN,DRIVE_RIGHT_SIGN};
    for(int i=0;i<2;i++) {
        if(reg==1) {
            uint8_t *p=data+4*channels[i];
            uint32_t raw=(uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | p[2]<<8 | p[3];
            s->count[i]=(int32_t)(raw*signs[i]);
        } else {
            uint8_t *p=data+2*channels[i];
            s->delta[i]=(int16_t)((p[0]<<8)|p[1])*signs[i];
        }
    }
    if(reg==2) {
        s->feedback=true;
        s->sample=HAL_GetTick();
    }
    reg=3-reg;
    return true;
}
