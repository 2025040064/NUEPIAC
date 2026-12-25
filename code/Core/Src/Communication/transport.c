#include "transport.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define DMA_BYTES 256
static UART_HandleTypeDef *const uart[2]={&huart3,&huart1};
static uint8_t dma_buf[2][DMA_BYTES];
static Parser parser[2];
static volatile uint32_t dma_error[2];
static volatile uint16_t trips;
static osThreadId_t link_id;
static osMessageQueueId_t rx,tx;
static uint16_t tx_seq[2][256];
static volatile uint32_t errors;

void trip(uint16_t cause) {
    taskENTER_CRITICAL();
    trips|=cause;
    taskEXIT_CRITICAL();
}
uint16_t take_trips(void) {
    taskENTER_CRITICAL();
    uint16_t cause=trips; trips=0;
    taskEXIT_CRITICAL();
    return cause;
}
unsigned pending_rx(void) {return osMessageQueueGetCount(rx);}
uint32_t bad_frames(void) {return errors;}
bool receive_message(Message *m) {return osMessageQueueGet(rx,m,NULL,0)==osOK;}
void reply(int port,const Frame *f) {
    Message m={.port=port,.frame=*f};
    if(osMessageQueuePut(tx,&m,0,0)!=osOK) trip(16);
}
void transmit(int port,Frame *f) {
    uint8_t bytes[73];
    if(f->type!=EVENT) f->seq=tx_seq[port][f->type]++;
    size_t n=encode(f,bytes);
    if(!n || HAL_UART_Transmit(uart[port],bytes,n,12)!=HAL_OK) trip(32);
}
void drain_replies(void) {
    Message m;
    for(int i=0;i<8 && osMessageQueueGet(tx,&m,NULL,0)==osOK;i++) transmit(m.port,&m.frame);
}
bool transport_start(void) {
    rx=osMessageQueueNew(24,sizeof(Message),NULL);
    tx=osMessageQueueNew(16,sizeof(Message),NULL);
    return rx && tx;
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h,uint16_t size) {
    (void)size;
    if(link_id) osThreadFlagsSet(link_id,h==uart[0]?1:2);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
    int p=h==uart[0]?0:1;
    dma_error[p]=1;
    if(link_id) osThreadFlagsSet(link_id,1<<p);
}
void link_task(void *arg) {
    (void)arg;
    unsigned tail[2]={0};
    link_id=osThreadGetId();
    for(int p=0;p<2;p++)
        if(HAL_UARTEx_ReceiveToIdle_DMA(uart[p],dma_buf[p],DMA_BYTES)!=HAL_OK) dma_error[p]=1;
    for(;;) {
        osThreadFlagsWait(3,osFlagsWaitAny,5);
        for(int p=0;p<2;p++) {
            if(dma_error[p]) {
                trip(32); dma_error[p]=0;
                HAL_UART_AbortReceive(uart[p]);
                parser[p].used=0;tail[p]=0;
                if(HAL_UARTEx_ReceiveToIdle_DMA(uart[p],dma_buf[p],DMA_BYTES)!=HAL_OK) dma_error[p]=1;
                continue;
            }
            unsigned end=(DMA_BYTES-__HAL_DMA_GET_COUNTER(uart[p]->hdmarx))%DMA_BYTES;
            while(tail[p]!=end) {
                Message m={.port=p};
                uint8_t x=dma_buf[p][tail[p]];
                tail[p]=(tail[p]+1)%DMA_BYTES;
                if(!feed(&parser[p],x,&m.frame)) continue;
                m.arrived=HAL_GetTick();
                if(m.frame.type==STOP && !m.frame.len) trip(8);
                if(osMessageQueuePut(rx,&m,0,0)!=osOK) trip(16);
            }
        }
        errors=parser[0].errors+parser[1].errors;
    }
}
