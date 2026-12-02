#include "i2c_protocol.h"
#include <string.h>
/* Version, command, sequence u16, offset u16, payload length, status,
 * 54 payload/padding bytes, CRC16-CCITT-FALSE over the first 62 bytes. */
static StrokeRecord input[RX_POINTS];
static struct {float x[TRACE_POINTS],y[TRACE_POINTS];uint8_t stroke[TRACE_POINTS],flags[TRACE_POINTS];} trace;
static uint16_t received,expected,traced;
static bool owned;
static uint32_t last_write;
static uint8_t previous[64],reply[64];
static bool cached;
enum { FORMAT=32, CHECKSUM, SEQUENCE, OFFSET, UNAVAILABLE };
static uint16_t u16(const uint8_t *p){return p[0]|((uint16_t)p[1]<<8);}
static void put16(uint8_t *p,unsigned x){p[0]=x;p[1]=x>>8;}
static void put32(uint8_t *p,uint32_t x){put16(p,x);put16(p+2,x>>16);}
static void putfloat(uint8_t *p,float x){uint32_t bits;memcpy(&bits,&x,4);put32(p,bits);}
static unsigned crc(const uint8_t *p){
    uint16_t v=0xffff;
    for(int i=0;i<62;i++){v^=(uint16_t)p[i]<<8;for(int j=0;j<8;j++)v=(v<<1)^((v&0x8000)?0x1021:0);}
    return v;
}
bool wire_observe(Tip p,uint8_t stroke,uint8_t flags){
    if(!owned)return true;
    if(traced==TRACE_POINTS)return false;
    trace.x[traced]=p.x;trace.y[traced]=p.y;trace.stroke[traced]=stroke;trace.flags[traced++]=flags;
    return true;
}
void wire_tick(uint32_t ms){
    if(owned && motion_task_state()==TASK_RECEIVING && ms-last_write>=5000){
        motion_command(HANDWRITE_CANCEL,0,NULL,0);owned=false;cached=false;
    }
}
static unsigned dispatch(const uint8_t *in,uint8_t *out,uint32_t ms){
    unsigned off=u16(in+4),len=in[6],cmd=in[1];
    const uint8_t *p=in+8;
    uint8_t *data=out+8;
    MotionTaskState state=motion_task_state();
    if(cmd!=WRITE_CHUNK && cmd!=READ_ORIGINAL && cmd!=READ_PREIK && off)return FORMAT;
    if(cmd!=START_HANDWRITING && cmd!=WRITE_CHUNK && cmd!=SELECT_FLASH && len)return FORMAT;
    switch(cmd){
    case PING: case GET_VERSION: data[0]=1;out[6]=1;return 0;
    case GET_STATUS: data[0]=state;data[1]=g_motion.status;data[2]=g_motion.done;
        put16(data+3,received);put32(data+5,g_motion.frames);out[6]=9;return 0;
    case START_HANDWRITING:{
        if(state!=TASK_IDLE)return MOTION_BUSY;
        if(len!=2 || !u16(p) || u16(p)>RX_POINTS)return FORMAT;
        unsigned e=motion_command(HANDWRITE_BEGIN,0,NULL,u16(p));
        if(!e){owned=true;received=traced=0;expected=u16(p);last_write=ms;}return e;}
    case WRITE_CHUNK:{
        if(!owned || state!=TASK_RECEIVING)return MOTION_BUSY;
        if(!len || len%5 || off!=received || received+len/5>expected)return OFFSET;
        int prior=received?input[received-1].stroke_id:-1;
        for(unsigned i=0;i<len;i+=5){
            int id=p[i+4];
            if((prior<0 && id!=0)||(id!=prior && id!=prior+1)||id>=STROKE_LIMIT)return BAD_STROKE_ID;
            prior=id;
        }
        for(unsigned i=0;i<len;i+=5)input[received++]=(StrokeRecord){(int16_t)u16(p+i),(int16_t)u16(p+i+2),p[i+4]};
        last_write=ms;return 0;}
    case COMMIT_HANDWRITING:
        if(!owned || state!=TASK_RECEIVING)return MOTION_BUSY;
        if(expected!=received)return OFFSET;
        return motion_command(HANDWRITE_COMMIT,0,input,received);
    case SELECT_FLASH:
        if(len!=1)return FORMAT;
        return motion_command(SELECT_PRESET,p[0],NULL,0);
    case CANCEL:{
        unsigned e=motion_command(HANDWRITE_CANCEL,0,NULL,0);
        if(!e){owned=false;received=traced=0;}return e;}
    case ACK_RESULT:{
        unsigned e=motion_command(TASK_ACK,0,NULL,0);
        if(!e){owned=false;received=traced=0;}return e;}
    case GET_RESULT_INFO:
        if(state!=TASK_COMPLETED)return UNAVAILABLE;
        put16(data,owned?received:0);put16(data+2,owned?traced:0);put16(data+4,g_motion.strokes);
        put32(data+6,g_motion.plans_cycles);put32(data+10,g_motion.clock_hz);out[6]=14;return 0;
    case READ_ORIGINAL: case READ_PREIK:{
        if(state!=TASK_COMPLETED || !owned)return UNAVAILABLE;
        unsigned n=cmd==READ_ORIGINAL?received:traced, stride=cmd==READ_ORIGINAL?13:10;
        if(off>=n)return OFFSET;
        while(off<n && out[6]+stride<=54){
            if(cmd==READ_ORIGINAL){
                StrokeRecord r=input[off];Tip t=map_point(&reference_model,r);
                put16(data,r.x);put16(data+2,r.y);data[4]=r.stroke_id;putfloat(data+5,t.x);putfloat(data+9,t.y);
            }else{putfloat(data,trace.x[off]);putfloat(data+4,trace.y[off]);data[8]=trace.stroke[off];data[9]=trace.flags[off];}
            data+=stride;out[6]+=stride;off++;
        }return 0;}
    default:return FORMAT;
    }
}
void wire_request(const uint8_t *in,size_t n,uint8_t out[64],uint32_t ms){
    wire_tick(ms);memset(out,0,64);
    if(n>=6)memcpy(out,in,6);
    if(n!=64 || in[0]!=1 || in[6]>54 || in[7])out[7]=FORMAT;
    else if(u16(in+62)!=crc(in))out[7]=CHECKSUM;
    else if(cached && !memcmp(in,previous,64)){memcpy(out,reply,64);return;}
    else if(cached && in[1]!=PING && u16(in+2)!=(uint16_t)(u16(previous+2)+1))out[7]=SEQUENCE;
    else{
        out[7]=dispatch(in,out,ms);put16(out+62,crc(out));
        memcpy(previous,in,64);memcpy(reply,out,64);cached=true;return;
    }
    put16(out+62,crc(out));
}
