#include "odometry.h"
#include "vehicle_config.h"
#include "wire.h"
#include <math.h>
#define PI 3.14159265f
int32_t encoder_delta(uint16_t current,uint16_t previous) {
    return (int16_t)(current-previous);
}
void dm_decode(DmData *d,const uint8_t data[8],uint32_t now) {
    if(data[0]==3) {
        d->sample.yaw_rad=IMU_SIGN*(get16(data+4)*(2*PI/65535)-PI);
        d->sample.time_ms=now; d->yaw=true;
    } else if(data[0]==2) {
        d->sample.gyro_z_rad_s=IMU_SIGN*(get16(data+6)*(69.76f/65535)-34.88f);
        d->gyro_time=now; d->gyro=true;
    }
}
void integrate(Pose *pose,ImuSample imu,EncoderSample enc,float meters_per_count) {
    bool ok=imu.valid && enc.valid && meters_per_count>0;
    if(ok && pose->valid) {
        float angle=pose->last_yaw+0.5f*remainderf(imu.yaw_rad-pose->last_yaw,2*PI);
        int32_t delta=(int32_t)((uint32_t)enc.counts-(uint32_t)pose->last_count);
        pose->x+=cosf(angle)*delta*meters_per_count;
        pose->y+=sinf(angle)*delta*meters_per_count;
    }
    pose->last_count=enc.counts;
    pose->last_yaw=imu.yaw_rad;
    pose->valid=ok;
}
