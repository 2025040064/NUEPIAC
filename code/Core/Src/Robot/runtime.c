#include "runtime.h"
#include "board.h"
#include "vehicle_config.h"
#include "transport.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>

typedef struct {MotorSpeed speed; uint32_t issued; bool stop;} WheelRequest;
typedef struct {Frame state,diag; uint8_t owner,display[4];} Snapshot;
static Vehicle car;
static DriveState drive;
static WheelRequest request;
static Snapshot status;
static osThreadId_t bus_id,threads[4];
static volatile uint32_t bus_alive;
static uint16_t peak,late;
static uint8_t raw_ir;
static Frame event;
static bool waiting;
static uint32_t sent;
static uint16_t event_seq;
static bool stopped(MotorSpeed s) {return s.left_mps==0 && s.right_mps==0;}
static RobotStatus send_speed(const MotorSpeed *s) {
    uint32_t now=HAL_GetTick();
    taskENTER_CRITICAL();
    bool zero=stopped(*s);
    bool stop_now=zero && !stopped(request.speed);
    // A pending stop must reach the bus before a new nonzero command.
    if(!request.stop || zero) {
        request.speed=*s;request.issued=now;
        request.stop|=stop_now;
    }
    bool ok=drive.connected;
    taskEXIT_CRITICAL();
    if(bus_id && stop_now) osThreadFlagsSet(bus_id,1);
    return ok || zero?ROBOT_OK:ROBOT_NOT_READY;
}
static void bus_task(void *arg) {
    (void)arg;
    DriveState s={0};
    uint32_t display_at=0,read_at=0;
    for(;;) {
        if(!s.connected) {
            s.connected=drive_init();
            if(!s.connected) {
                s.failures++;
                taskENTER_CRITICAL();drive=s;taskEXIT_CRITICAL();
                bus_alive=HAL_GetTick();osDelay(250);continue;
            }
        }
        taskENTER_CRITICAL();
        WheelRequest current=request;
        uint8_t fields[4]; memcpy(fields,status.display,4);
        taskEXIT_CRITICAL();
        uint32_t now=HAL_GetTick();
        bool expired=now-current.issued>=MOTION_MS;
        MotorSpeed set=(current.stop||expired)?(MotorSpeed){0}:current.speed;
        if(!drive_send(set)) {
            s.connected=false; s.feedback=false; s.failures++;
            trip(2);
            drive_send((MotorSpeed){0});
        } else {
            s.write_time=HAL_GetTick();
            if(current.stop) {
                taskENTER_CRITICAL();request.stop=false;taskEXIT_CRITICAL();
            }
            if(now-read_at>=20) {
                read_at=now;
                if(!drive_read(&s)) {
                    s.feedback=false;s.failures++;
                    if(!stopped(set)) {
                        drive_send((MotorSpeed){0}); s.connected=false;trip(2);
                    }
                }
            }
            if(s.connected && now-display_at>=(s.display?20:1000) && HAL_GetTick()-now<10) {
                display_at=now;
                s.display=oled_step(fields);
            }
        }
        taskENTER_CRITICAL();drive=s;taskEXIT_CRITICAL();
        bus_alive=HAL_GetTick();
        uint32_t used=bus_alive-now;
        osThreadFlagsWait(1,osFlagsWaitAny,used<20?20-used:1);
    }
}

static void report_task(void *arg) {
    (void)arg;
    uint32_t last=0,diag=0;
    for(;;) {
        drain_replies();
        uint32_t now=HAL_GetTick();
        if(now-last>=50) {
            last=now;
            taskENTER_CRITICAL();
            Snapshot s=status;
            taskEXIT_CRITICAL();
            if(s.state.type) {
                transmit(s.owner,&s.state);
                if(!s.state.data[0]) transmit(1,&s.state);
                if(now-diag>=200) {
                    diag=now;
                    for(int i=0;i<4;i++) put16(s.diag.data+22+i*2,osThreadGetStackSpace(threads[i]));
                    transmit(s.owner,&s.diag);
                    if(!s.state.data[0]) transmit(1,&s.diag);
                }
            }
        }
        osDelay(5);
    }
}
static void acknowledge(const Message *m,uint8_t result) {
    Frame f={.type=ACK,.len=4,.data={m->frame.type}};
    put16(f.data+1,m->frame.seq);f.data[3]=result;
    reply(m->port,&f);
}
static void handle_messages(uint32_t now,DriveState motor) {
    uint16_t faults=take_trips();
    if(car.mode && now-car.beat>=HEARTBEAT_MS) faults|=1;
    if(faults) {
        car.fault|=faults;
        disable_vehicle(&car);
    }
    unsigned n=pending_rx();
    if(n>peak) peak=n;
    Message m;
    for(unsigned i=0;i<n && receive_message(&m);i++) {
        int type=m.frame.type;
        uint8_t result=0;
        if(type==STOP && !m.frame.len) {
            disable_vehicle(&car);faults|=8;
        } else if(faults || HAL_GetTick()-m.arrived>50) result=4;
        else if(type==MODE && m.frame.len==2 && m.frame.data[0]==AUTO_RUN &&
                m.frame.data[1] && !motor.connected) result=3;
        else if(type==ACK) {
            if(m.port==car.owner && m.frame.len==4 && m.frame.data[0]==EVENT &&
               get16(m.frame.data+1)==event.seq && !m.frame.data[3]) waiting=false;
            continue;
        }
        else result=command(&car,m.port,&m.frame,m.arrived);
        if(result || type==MODE || type==STOP || type==COLLECT || type==GIMBAL || type==MANUAL_SERVO || type==CALIBRATE)
            acknowledge(&m,result);
    }
}
static void capture(DriveState motor,ImuSample imu,EncoderSample enc,uint32_t now) {
    uint8_t valid=(imu.valid?1:0)|(enc.valid?2:0)|(car.ir!=UNKNOWN?4:0)|
        (car.pose.valid?8:0)|(motor.connected?16:0)|(motor.feedback && now-motor.sample<120?32:0)|
        (motor.display?64:0)|(car.mode==SIMULATE?128:0);
    Snapshot s={.owner=car.mode?car.owner:0,.display={car.mode,car.fault,car.head.phase,car.claw.phase}};
    state_frame(&car,&s.state,imu,enc,motor.speed,valid);
    s.diag.type=DIAGNOSTIC;s.diag.len=36;
    s.diag.data[34]=raw_ir; s.diag.data[35]=car.calibrated;
    uint8_t *p=s.diag.data;
    put32(p,motor.count[0]);put32(p+4,motor.count[1]);
    put16(p+8,motor.delta[0]);put16(p+10,motor.delta[1]);
    put32(p+12,motor.failures);put16(p+16,bad_frames());put16(p+18,peak);put16(p+20,late);
    put16(p+30,lroundf(car.target.left_mps*1000));put16(p+32,lroundf(car.target.right_mps*1000));
    taskENTER_CRITICAL();status=s;taskEXIT_CRITICAL();
}

static void events(uint32_t now) {
    if(!car.mode) {waiting=false;return;}
    Collector *c=&car.claw;
    if(c->event) {
        event=(Frame){.type=EVENT,.len=5,.seq=++event_seq};
        put16(event.data,c->job); event.data[2]=c->attempt;
        event.data[3]=c->event;event.data[4]=c->reason;
        c->event=0;
        waiting=true;sent=now-150;
    }
    if(waiting && now-sent>=150) {reply(car.owner,&event);sent=now;}
}
static void start_watchdog(void) {
    // Independent watchdog, about two seconds at nominal 32 kHz LSI.
    IWDG->KR=0xcccc; IWDG->KR=0x5555;
    IWDG->PR=4; IWDG->RLR=999;
    IWDG->KR=0xaaaa;
}
static osThreadId_t spawn(const char *name,osThreadFunc_t fn,osPriority_t priority) {
    osThreadAttr_t attr={.name=name,.priority=priority,.stack_size=3072};
    osThreadId_t id=osThreadNew(fn,NULL,&attr);
    if(!id) Error_Handler();
    return id;
}
void runtime_start(void) {
    if(!transport_start()) Error_Handler();
    vehicle_init(&car,send_speed,board_servo);
    if(!board_start()) car.fault|=64;
    threads[0]=osThreadGetId();
    threads[1]=bus_id=spawn("i2c",bus_task,osPriorityAboveNormal);
    threads[2]=spawn("link",link_task,osPriorityNormal);
    threads[3]=spawn("report",report_task,osPriorityBelowNormal);
    bus_alive=HAL_GetTick();
    start_watchdog();
    uint32_t next=osKernelGetTickCount();
    for(;;) {
        taskENTER_CRITICAL();
        DriveState motor=drive;
        taskEXIT_CRITICAL();
        uint32_t now=HAL_GetTick();
        handle_messages(now,motor);
        ImuSample imu; EncoderSample enc; uint8_t ir;
        sample_board(now,&imu,&enc,&ir);
        raw_ir=ir;
        if(car.mode!=SIMULATE)
            car.ir=!car.ir_mode || ir==UNKNOWN?UNKNOWN:(car.ir_mode==1?!ir:ir);
        if(car.drive_rev && motor.feedback) {
            float ratio=3.14159265f*DRIVE_DIAMETER_M/(car.drive_rev*0.020f);
            motor.speed=(MotorSpeed){motor.delta[0]*ratio,motor.delta[1]*ratio};
        } else motor.feedback=false;
        float scale=car.rear_rev?3.14159265f*REAR_DIAMETER_M/car.rear_rev:0;
        integrate(&car.pose,imu,enc,scale);
        now=HAL_GetTick();
        control(&car,now);
        events(now);
        capture(motor,imu,enc,now);
        if(now-bus_alive<500) IWDG->KR=0xaaaa;
        next+=10;
        uint32_t tick=osKernelGetTickCount();
        if((int32_t)(next-tick)<=0) {late++;next=tick+1;}
        osDelayUntil(next);
    }
}
