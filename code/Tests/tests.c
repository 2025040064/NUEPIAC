#include "vehicle.h"
#include "vehicle_config.h"
#include "chassis.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
static MotorSpeed output;
static int writes;
static RobotStatus drive(const MotorSpeed *s) {output=*s;writes++;return ROBOT_OK;}
static RobotStatus pwm(ServoId id,float angle) {(void)id;(void)angle;writes++;return ROBOT_OK;}
static void serial_test(void) {
    assert(wire_crc((const uint8_t *)"123456789",9)==0x29b1);
    Frame a={TARGET,9,65535,{1,0,1,0,2,0xff,0xff,4,0}},b;
    Parser parser={0};
    uint8_t buf[73];
    size_t n=encode(&a,buf);
    int count=0;
    feed(&parser,0xa5,&b);
    for(int j=0;j<3;j++) {
        for(size_t i=0;i<n;i++) count+=feed(&parser,buf[i]^(j==0 && i==8),&b);
    }
    assert(count==2 && parser.errors==1 && !memcmp(a.data,b.data,9));
    assert(b.seq==65535 && newer(0,b.seq) && !newer(b.seq,0));
}
static void tracking_test(void) {
    Gimbal g={0};
    gimbal_mode(&g,1,0,0,0);
    assert(gimbal_sample(&g,2,1,1,500,0,10));
    assert(g.pan>0);
    float pan=g.pan;
    gimbal_sample(&g,2,2,0,0,0,20);
    for(int i=1;i<=28;i++) {
        uint32_t t=20+i*100;
        assert(gimbal_sample(&g,2,2+i,0,0,0,t));
        gimbal_tick(&g,t);
        if(i<3) assert(g.phase==LOST && g.pan==pan);
        if(i>=3 && i<27) assert(g.phase==LOCAL);
        if(i>=27) assert(g.phase==SCAN);
        Gimbal retry=g;
        assert(gimbal_sample(&retry,2,31,2,0,0,t+1) && retry.phase==TRACK);
    }
    assert(!gimbal_sample(&g,2,30,2,100,100,2900));
    gimbal_tick(&g,3020); assert(g.phase==FROZEN);
    gimbal_mode(&g,2,120,-60,3100);
    for(int t=3120;t<5100;t+=20) gimbal_tick(&g,t);
    assert(g.pan==PAN_LIMIT && g.tilt==-TILT_LIMIT);
}
static void collector_test(void) {
    Collector c={0};
    for(int i=0;i<4;i++) {
        assert(collect_cmd(&c,1,i,1,0));
        assert(!collect_cmd(&c,1,i,1,1));
        assert(inner_update(&c,1,i,0,0,0));
        collect_tick(&c,1,1);assert(c.phase==RECHECK);
        assert(inner_update(&c,1,i,1,0,200));
        collect_tick(&c,1,201);
        assert(c.phase==(i==3?EXHAUSTED:RETRY) && !c.closed);
    }
    assert(!collect_cmd(&c,1,4,1,0));
    assert(collect_cmd(&c,2,0,1,0));
    assert(!inner_update(&c,1,0,2,1,1));
    inner_update(&c,2,0,2,0,10);collect_tick(&c,1,10);
    inner_update(&c,2,0,3,1,200);collect_tick(&c,1,210);
    assert(c.phase==CARRYING && c.closed);
    assert(collect_cmd(&c,2,0,2,300) && !c.closed);
    assert(collect_cmd(&c,3,0,1,400));
    collect_tick(&c,UNKNOWN,810);assert(c.phase==UNAVAILABLE && !c.closed);
}
static void motion_test(void) {
    Vehicle v; vehicle_init(&v,drive,pwm);
    Frame mode={MODE,2,1,{DEBUG_RUN,1}},jog={JOG,4,1,{80,0,0,0}};
    assert(command(&v,0,&mode,0)==2);
    assert(!command(&v,1,&mode,0));
    assert(!command(&v,1,&jog,1));control(&v,1);
    assert(output.left_mps>0.07f);
    assert(!command(&v,1,&jog,130));control(&v,151);
    assert(output.left_mps==0);
    control(&v,500);assert(v.mode==OFF);
    mode.data[0]=SIMULATE;mode.seq++;
    assert(!command(&v,1,&mode,600));
    int before=writes;
    Frame scan={GIMBAL,5,1,{1}},target={TARGET,9,1,{1,0,1,0,1,120}},move={MOTION,7,1,{0,0,0xe8,3,1,1,0}};
    assert(!command(&v,1,&scan,601));assert(!command(&v,1,&target,602));
    assert(command(&v,1,&move,603)==2);
    target.seq++;target.data[2]++;target.data[4]=2;move.seq++;
    assert(!command(&v,1,&target,610));assert(!command(&v,1,&move,611));control(&v,620);
    assert(v.target.left_mps<0 && v.target.right_mps>0 && writes==before);
    target.seq++;target.data[2]++;target.data[4]=0;
    command(&v,1,&target,630);control(&v,640);
    assert(v.target.left_mps==0 && writes==before);
    disable_vehicle(&v);
    assert(Chassis_Update((MotionCommand){1,5},0.2f,0.3f)==ROBOT_OK);
    assert(fabsf(output.left_mps-0.1f)<0.0001f && fabsf(output.right_mps-0.3f)<0.0001f);
}
static void sensors_test(void) {
    assert(encoder_delta(1,65534)==3 && encoder_delta(65534,1)==-3);
    Pose p={0}; ImuSample imu={1,3.13f,0,true}; EncoderSample e={1,0,true};
    integrate(&p,imu,e,0.01f);
    imu.yaw_rad=-3.13f;e.counts=100;integrate(&p,imu,e,0.01f);
    assert(fabsf(p.x+1)<0.001f && fabsf(p.y)<0.001f);
    imu.valid=false;integrate(&p,imu,e,0.01f);
    imu.valid=true;e.counts=200;integrate(&p,imu,e,0.01f);
    assert(fabsf(p.x+1)<0.001f);
    DmData d={0};uint8_t raw[8]={3,0,0,0,0,128,255,255};
    dm_decode(&d,raw,9);assert(d.yaw && fabsf(d.sample.yaw_rad)<0.0001f);
    raw[0]=2;dm_decode(&d,raw,10);assert(d.gyro && d.sample.gyro_z_rad_s>34);
}
static void calibration_test(void) {
    Vehicle v;vehicle_init(&v,drive,pwm);
    Frame config={0x23,8,1,{0}};
    put16(config.data,150);put16(config.data+2,1320);put16(config.data+4,2048);
    config.data[6]=1; config.data[7]=0xa5;
    assert(command(&v,0,&config,0)!=0);
    assert(command(&v,1,&config,10)==0);
    Frame mode={MODE,2,2,{1,1}};
    assert(command(&v,0,&mode,20)==0);
    config.seq++;
    assert(command(&v,1,&config,30)!=0);
    Frame motion={MOTION,7,1,{100,0,0,0,0,0,0}};
    assert(command(&v,0,&motion,31)==0);
    control(&v,40);assert(output.left_mps>0.09f);
    control(&v,181);assert(output.left_mps==0);
    disable_vehicle(&v);
}
int main(void) {
    serial_test();tracking_test();collector_test();motion_test();sensors_test();calibration_test();
    puts("PASS wire tracking collector motion sensors");
    return 0;
}
