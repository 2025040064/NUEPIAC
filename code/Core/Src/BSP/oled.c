#include "board.h"
#include "vehicle_config.h"
#include "i2c.h"
#include <string.h>

// SSD1306 128x64. Four hex fields: mode, faults, gimbal, collector.
static bool write_oled(uint8_t mode,const uint8_t *buf,int n) {
    return HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS<<1,mode,I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)buf,n,5)==HAL_OK;
}
bool oled_step(const uint8_t status[4]) {
    static const uint8_t init[]={0xae,0xd5,0x80,0xa8,63,0xd3,0,0x40,0x8d,0x14,
        0x20,2,0xa1,0xc8,0xda,0x12,0x81,0x70,0xd9,0xf1,0xdb,0x40,0xa4,0xa6,0xaf};
    static const uint8_t digits[16][3]={
        {31,17,31},{18,31,16},{29,21,23},{21,21,31},{7,4,31},{23,21,29},
        {31,21,29},{1,1,31},{31,21,31},{23,21,31},{30,5,30},{31,21,10},
        {31,17,17},{31,17,14},{31,21,17},{31,5,5}};
    static const uint8_t label[][5]={{31,2,4,2,31},{31,5,5,0,0},{31,17,21,29,0},{31,17,17,0,0}};
    static int block=-1;
    static uint8_t previous[4];
    static int row;
    if(block<0) {
        if(!write_oled(0,init,sizeof init)) return false;
        block=0; memset(previous,0xff,sizeof previous);
        return true;
    }
    uint8_t data[16]={0};
    int col=0,page;
    if(block<64) {
        page=block/8; col=16*(block%8);
    } else {
        int i=0;
        while(i<4 && previous[row]==status[row]) {row=(row+1)%4;i++;}
        if(i==4) return true;
        page=row*2;
        memcpy(data,label[row],5);
        memcpy(data+7,digits[status[row]>>4],3);
        memcpy(data+12,digits[status[row]&15],3);
    }
    uint8_t cmd[]={0xb0+page,col&15,0x10+(col>>4)};
    if(!write_oled(0,cmd,3) || !write_oled(0x40,data,sizeof data)) {block=-1;return false;}
    if(block<64) block++;
    else {previous[row]=status[row];row=(row+1)%4;}
    return true;
}
