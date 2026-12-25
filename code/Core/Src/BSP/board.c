#include "board.h"
#include "vehicle_config.h"
#include "tim.h"
#include "can.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

static DmData dm;
static uint16_t previous;
static uint32_t accumulated;
static bool encoder_ready,can_ready;
static bool pwm_on[3];

RobotStatus board_servo(ServoId id,float degrees) {
    static const uint32_t channel[]={TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3};
    static const int mid[]=SERVO_MID_US, low[]=SERVO_LOW_US, high[]=SERVO_HIGH_US;
    static const float scale[]=SERVO_US_DEG;
    if((unsigned)id>=3 || !isfinite(degrees)) return ROBOT_ERROR;
    int us=lroundf(mid[id]+(degrees-90)*scale[id]);
    if(us<low[id]) us=low[id];
    if(us>high[id]) us=high[id];
    __HAL_TIM_SET_COMPARE(&htim4,channel[id],us);
    if(!pwm_on[id]) {
        if(HAL_TIM_PWM_Start(&htim4,channel[id])!=HAL_OK) return ROBOT_ERROR;
        pwm_on[id]=true;
    }
    return ROBOT_OK;
}
// FIFO0 only accepts the configured standard data ID. Copy in ISR, decode in ControlTask.
static volatile uint8_t inbox[2][8];
static volatile uint32_t arrival[2];
static volatile uint8_t ready;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can) {
    CAN_RxHeaderTypeDef h;
    uint8_t b[8];
    if(HAL_CAN_GetRxMessage(can,CAN_RX_FIFO0,&h,b)!=HAL_OK || h.DLC!=8 ||
       h.IDE!=CAN_ID_STD || h.RTR!=CAN_RTR_DATA || h.StdId!=IMU_REPLY_ID ||
       (b[0]!=2 && b[0]!=3)) return;
    unsigned index=b[0]-2;
    for(int i=0;i<8;i++) inbox[index][i]=b[i];
    arrival[index]=HAL_GetTick();
    ready|=1<<index;
}
static RobotStatus read_imu(ImuSample *sample) {
    *sample=dm.sample;
    uint32_t now=HAL_GetTick();
    sample->valid=can_ready && dm.yaw && dm.gyro && now-sample->time_ms<100 && now-dm.gyro_time<100;
    return sample->valid?ROBOT_OK:ROBOT_NOT_READY;
}
static RobotStatus read_encoder(EncoderSample *sample) {
    if(!encoder_ready) return ROBOT_NOT_READY;
    uint16_t count=__HAL_TIM_GET_COUNTER(&htim1);
    accumulated+=REAR_SIGN*encoder_delta(count,previous);
    previous=count;
    *sample=(EncoderSample){HAL_GetTick(),(int32_t)accumulated,true};
    return ROBOT_OK;
}
bool board_start(void) {
    Encoder_Init(read_encoder);
    Imu_Init(read_imu);
    encoder_ready=HAL_TIM_Encoder_Start(&htim1,TIM_CHANNEL_ALL)==HAL_OK;
    previous=__HAL_TIM_GET_COUNTER(&htim1);
    CAN_FilterTypeDef f={.FilterBank=0,.FilterScale=CAN_FILTERSCALE_32BIT,
        .FilterMode=CAN_FILTERMODE_IDMASK,.FilterIdHigh=IMU_REPLY_ID<<5,
        .FilterMaskIdHigh=0xffe0,.FilterMaskIdLow=6,
        .FilterActivation=ENABLE,.FilterFIFOAssignment=CAN_RX_FIFO0,.SlaveStartFilterBank=14};
    can_ready=HAL_CAN_ConfigFilter(&hcan1,&f)==HAL_OK && HAL_CAN_Start(&hcan1)==HAL_OK &&
              HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING)==HAL_OK;
    return encoder_ready && can_ready;
}
void sample_board(uint32_t now,ImuSample *imu,EncoderSample *enc,uint8_t *ir) {
    static unsigned reg;
    static int candidate=-1,stable;
    if(can_ready) {
        uint8_t local[2][8];
        uint32_t time[2];
        taskENTER_CRITICAL();
        uint8_t mask=ready;
        ready=0;
        for(int j=0;j<2;j++) {
            for(int i=0;i<8;i++) local[j][i]=inbox[j][i];
            time[j]=arrival[j];
        }
        taskEXIT_CRITICAL();
        for(int j=0;j<2;j++) if(mask&(1<<j)) dm_decode(&dm,local[j],time[j]);
        if(HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)) {
            CAN_TxHeaderTypeDef h={.StdId=0x6ff,.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA,.DLC=4};
            uint8_t req[8]={IMU_NODE_ID&255,IMU_NODE_ID>>8,2+reg,0xcc};
            uint32_t box;
            if(HAL_CAN_AddTxMessage(&hcan1,&h,req,&box)==HAL_OK) reg^=1;
        }
    }
    Imu_Read(imu); Encoder_Read(enc);
    int blocked=HAL_GPIO_ReadPin(IR_IN_GPIO_Port,IR_IN_Pin)==GPIO_PIN_SET;
    if(candidate!=blocked) {candidate=blocked;stable=0;}
    if(stable<3) stable++;
    *ir=stable==3?candidate:UNKNOWN;
    (void)now;
}
