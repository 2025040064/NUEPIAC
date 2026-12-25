#include "wire.h"
#include <string.h>
uint16_t wire_crc(const uint8_t *p,size_t len) {
    uint16_t crc=0xffff;
    while(len--) {
        crc ^= *p++ << 8;
        for(int i=0;i<8;i++) crc=(crc&0x8000)?(crc<<1)^0x1021:crc<<1;
    }
    return crc;
}
size_t encode(const Frame *f,uint8_t *out) {
    if(f->len>64) return 0;
    out[0]=0xa5; out[1]=0x5a; out[2]=1; out[3]=f->type;
    put16(out+4,f->seq); out[6]=f->len;
    memcpy(out+7,f->data,f->len);
    put16(out+7+f->len,wire_crc(out+2,5+f->len));
    return 9+f->len;
}
static void drop(Parser *p,int count) {
    p->used-=count;
    memmove(p->buf,p->buf+count,p->used);
}
bool feed(Parser *p,uint8_t byte,Frame *f) {
    p->buf[p->used++]=byte;
    const uint8_t *b=p->buf;
    while(p->used>=2) {
        if(b[0]!=0xa5 || b[1]!=0x5a) {drop(p,1);continue;}
        if(p->used<7) break;
        int n=b[6];
        if(b[2]==1 && n<=64) {
            if(p->used<n+9) break;
            if(get16(b+7+n)==wire_crc(b+2,n+5)) {
                f->type=b[3]; f->seq=get16(b+4); f->len=n;
                memcpy(f->data,b+7,n);
                drop(p,n+9);
                return true;
            }
        }
        p->errors++;
        drop(p,1);
    }
    return false;
}
