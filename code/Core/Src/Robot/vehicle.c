#include "vehicle.h"
#include "vehicle_config.h"
#include "communication.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

// One owner (ControlTask), matching the original Robot/Motor singletons.
static Vehicle *vehicle;
static MotorWrite hardware;
static RobotStatus dispatch(const MotorSpeed *s) {
    vehicle->target=*s;
    if(vehicle->mode==SIMULATE) return ROBOT_OK;
    return hardware(s);
}
static void halt(Vehicle *v) {
    Comm_Init();
    v->dependent=false; v->jog=false;
    v->target=(MotorSpeed){0};
    Motor_Stop();
}
void disable_vehicle(Vehicle *v) {
    halt(v);
    Robot_SetEnabled(false);
    if(v->mode==SIMULATE) {
        v->claw=(Collector){0}; v->head=(Gimbal){0};
        v->ir=UNKNOWN;
    }
    v->mode=OFF;
    gimbal_mode(&v->head,0,0,0,0);
    v->claw.phase=IDLE; v->claw.event=0;
    memset(v->manual,0,sizeof(v->manual));
    memset(v->positioned,0,sizeof(v->positioned));
}
void vehicle_init(Vehicle *v,MotorWrite motor,ServoWrite servo) {
    *v=(Vehicle){.ir=UNKNOWN,.track_m=TRACK_M,.drive_rev=DRIVE_COUNTS_REV,
        .rear_rev=REAR_COUNTS_REV,.calibrated=VEHICLE_CALIBRATED,
        .ir_mode=IR_VERIFIED?(IR_ACTIVE_LOW?1:2):0};
    vehicle=v; hardware=motor;
    Servo_Init(servo);
    Robot_Init((RobotConfig){TRACK_M,MAX_SPEED_MPS,MOTION_MS},dispatch);
}
static bool collecting(const Vehicle *v) {
    return v->claw.phase==WAITING || v->claw.phase==RECHECK;
}
static bool locked(Vehicle *v,uint32_t now) {
    return v->head.phase==TRACK && v->head.seen==2 &&
           v->target_id==v->head.id && now-v->head.sample<CAMERA_MS;
}
static uint8_t accept(Vehicle *v,int port,const Frame *f,uint32_t now) {
    const uint8_t *d=f->data;
    int n=f->len;
    // Only accept explicit, volatile calibration from the local port at rest.
    if(f->type==CALIBRATE) {
        if(port!=1 || v->mode) return 2;
        if(n!=8 || d[7]!=0xa5 || d[6]<1 || d[6]>2 || get16(d)<50 ||
           get16(d)>500 || !get16(d+2) || !get16(d+4)) return 1;
        v->track_m=get16(d)*0.001f;
        v->drive_rev=get16(d+2); v->rear_rev=get16(d+4); v->ir_mode=d[6];
        v->pose=(Pose){0};
        v->calibrated=true;
        return 0;
    }
    if(f->type==MODE) {
        if(n!=2 || d[1]>1 || d[0]>SIMULATE) return 1;
        if(!d[1] || !d[0]) {disable_vehicle(v);return 0;}
        if(v->mode || (port==0)!=(d[0]==AUTO_RUN)) return 2;
        if(d[0]==AUTO_RUN && (!v->calibrated || v->track_m<=0 || !v->ir_mode ||
                              !v->drive_rev || !v->rear_rev)) return 3;
        v->mode=d[0]; v->owner=port; v->beat=now;
        v->fault=0;
        if(v->mode==SIMULATE) {
            v->ir=UNKNOWN; v->head=(Gimbal){0}; v->claw=(Collector){0};
        }
        Robot_Init((RobotConfig){v->mode==SIMULATE?0.16f:v->track_m,MAX_SPEED_MPS,MOTION_MS},dispatch);
        Robot_SetEnabled(true);
        return 0;
    }
    if(!v->mode || v->owner!=port) return 2;
    switch(f->type) {
    case HEARTBEAT:
        if(n) return 1;
        v->beat=now; break;
    case MOTION: {
        if(n!=7 || d[4]>1) return 1;
        if(collecting(v)) return 2;
        v->target_id=get16(d+5);
        if(d[4] && !locked(v,now)) {halt(v);return 2;}
        if(v->track_m<=0 && v->mode!=SIMULATE) return 3;
        v->jog=false; v->dependent=d[4];
        MotionCommand m={(int16_t)get16(d)*0.001f,(int16_t)get16(d+2)*0.001f};
        if(!Comm_AcceptMotion(m,now)) return 1;
        break;
    }
    case TARGET: {
        if(n!=9 || d[4]>2) return 1;
        int x=(int16_t)get16(d+5),y=(int16_t)get16(d+7);
        if(abs(x)>1000 || abs(y)>1000) return 1;
        if(!gimbal_sample(&v->head,get16(d),get16(d+2),d[4],x,y,now)) return 2;
        if(v->dependent && !locked(v,now)) halt(v);
        break;
    }
    case GIMBAL:
        if(n!=5 || d[0]>2) return 1;
        v->manual[0]=v->manual[1]=false;
        v->positioned[0]=v->positioned[1]=true;
        gimbal_mode(&v->head,d[0],(int16_t)get16(d+1)*0.1f,(int16_t)get16(d+3)*0.1f,now);
        if(v->dependent) halt(v);
        break;
    case COLLECT:
        if(n!=4) return 1;
        if(!collect_cmd(&v->claw,get16(d),d[2],d[3],now)) return 2;
        halt(v);
        v->manual[2]=false;
        v->positioned[2]=true;
        break;
    case INNER:
        if(n!=6) return 1;
        if(!inner_update(&v->claw,get16(d),d[2],get16(d+3),d[5],now)) return 2;
        break;
    case SIM_IR:
        if(n!=1 || d[0]>UNKNOWN || v->mode!=SIMULATE) return 1;
        v->ir=d[0]; break;
    case JOG: {
        if(n!=4 || v->mode==AUTO_RUN || collecting(v)) return 2;
        int left=(int16_t)get16(d), right=(int16_t)get16(d+2);
        if(abs(left)>100 || abs(right)>100) return 1;
        Comm_Init(); v->dependent=false; v->jog=true; v->jog_time=now;
        v->target=(MotorSpeed){left*0.001f,right*0.001f};
        break;
    }
    case MANUAL_SERVO: {
        if(n!=3 || v->mode==AUTO_RUN || d[0]>=3 || collecting(v)) return 2;
        int angle=get16(d+1);
        if(angle>1800) return 1;
        if(d[0]<2) gimbal_mode(&v->head,0,0,0,now);
        v->manual[d[0]]=v->positioned[d[0]]=true;
        v->angle[d[0]]=angle*0.1f;
        break;
    }
    default:return 1;
    }
    return 0;
}
// 0 accepted, 1 malformed, 2 not allowed, 3 uncalibrated, 4 stale.
uint8_t command(Vehicle *v,int port,const Frame *f,uint32_t now) {
    int type=f->type;
    if(type==STOP && !f->len) {disable_vehicle(v);return 0;}
    if(type>=40 || port<0 || port>1) return 1;
    if(v->used[port][type]) {
        if(f->seq==v->seq[port][type]) return v->result[port][type];
        if(!newer(f->seq,v->seq[port][type]) && !(type==MODE && !v->mode)) return 4;
    }
    uint8_t result=accept(v,port,f,now);
    if(!result && type==MODE && v->mode) memset(v->used[port],0,sizeof(v->used[port]));
    v->used[port][type]=true;
    v->seq[port][type]=f->seq;
    v->result[port][type]=result;
    return result;
}

void control(Vehicle *v,uint32_t now) {
    if(!v->mode) return;
    if(now-v->beat>=HEARTBEAT_MS) {
        v->fault|=1;
        disable_vehicle(v); return;
    }
    gimbal_tick(&v->head,now);
    if(v->dependent && !locked(v,now)) halt(v);
    if(collecting(v)) collect_tick(&v->claw,v->ir,now);
    if(v->jog && now-v->jog_time>=MOTION_MS) halt(v);
    RobotStatus result=v->jog?Motor_SetSpeed(v->target):Robot_Step(now);
    if(result!=ROBOT_OK) {v->fault|=2;disable_vehicle(v);return;}
    if(now-v->servo_time<20) return;
    v->servo_time=now;
    float angles[]={90+v->head.pan,90+v->head.tilt,v->claw.closed?CLAW_CLOSED:CLAW_OPEN};
    for(int i=0;i<3;i++) {
        if(!v->positioned[i]) continue;
        if(!v->manual[i]) v->angle[i]=angles[i];
        if(v->mode!=SIMULATE && Servo_SetAngle((ServoId)i,v->angle[i])!=ROBOT_OK) {
            v->fault|=4;disable_vehicle(v);return;
        }
    }
}
static int16_t milli(float x) {
    return (int16_t)lroundf(fminf(32767,fmaxf(-32768,x*1000)));
}
void state_frame(const Vehicle *v,Frame *f,ImuSample imu,EncoderSample enc,MotorSpeed speed,uint8_t valid) {
    f->type=STATE; f->len=33;
    uint8_t *d=f->data;
    d[0]=v->mode; d[1]=v->mode!=0;
    put16(d+2,v->fault); put16(d+4,valid);
    put16(d+6,milli(speed.left_mps)); put16(d+8,milli(speed.right_mps));
    put32(d+10,enc.counts); put32(d+14,(int32_t)(v->pose.x*1000)); put32(d+18,(int32_t)(v->pose.y*1000));
    put16(d+22,milli(imu.yaw_rad)); put16(d+24,milli(imu.gyro_z_rad_s));
    put16(d+26,lroundf(v->head.pan*10)); put16(d+28,lroundf(v->head.tilt*10));
    d[30]=v->head.phase; d[31]=v->claw.phase; d[32]=v->ir;
}
