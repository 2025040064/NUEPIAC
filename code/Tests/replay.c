#include "vehicle.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static int writes;
static RobotStatus drive(const MotorSpeed *s) {
    (void)s;writes++;return ROBOT_OK;
}
static RobotStatus servo(ServoId id,float a) {
    (void)id;(void)a;writes++;return ROBOT_OK;
}
int main(void) {
    Vehicle v;
    vehicle_init(&v,drive,servo);
    Parser parser={0};
    Frame f;
    int seen=0, count=0;
    uint32_t now=0;
    int initial=writes;
    char line[512];
    while(fgets(line,sizeof line,stdin)) {
        char *p;
        uint32_t t=(uint32_t)(strtod(line,&p)*1000+0.5);
        for(;now<t;now+=10) {
            if(v.mode && now%100==0) {
                Frame beat={HEARTBEAT,0,(uint16_t)(now/100),{0}};
                assert(!command(&v,1,&beat,now));
            }
            control(&v,now);
            if(v.head.phase==LOCAL) seen|=1;
            if(v.head.phase==TRACK) seen|=2;
            if(v.claw.phase==CARRYING) seen|=4;
            if(v.claw.phase==RELEASED) seen|=8;
            if(v.target.left_mps>0 && v.target.right_mps<0) seen|=16;
            assert(writes==initial);
        }
        while(*p) {
            char *end;
            int value=(int)strtol(p,&end,16);
            if(end==p) break;
            p=end;
            if(feed(&parser,value,&f)) {
                assert(!command(&v,1,&f,t));
                count++;
            }
        }
    }
    assert(count>50 && seen==31 && !parser.errors && !v.mode);
    printf("PASS replay %d frames, 5 milestones, no physical output during simulation\n",count);
}
