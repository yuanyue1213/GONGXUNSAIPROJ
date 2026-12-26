/* 调试协议：ASCII、LF结尾。只接受明确的单次动作，不接受比赛流程上传。 */
#ifndef DEBUG_PROTOCOL_H
#define DEBUG_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
typedef enum { DBG_STOP,DBG_INIT,DBG_POSE,DBG_ARM,DBG_SERVO,DBG_MOVE,DBG_TURN,
               DBG_ALIGN,DBG_CENTER,DBG_PARALLEL,DBG_UNALIGN,DBG_STOW,DBG_QR,DBG_STATUS } DebugOp;
typedef struct {
    uint32_t id; DebugOp op;
    int r,z,base_us,rpm,slot,zone,target,amount;
    int slot_r,slot_z,slot_base_us; /* 车载槽位姿态；slot_r=-1表示使用固件默认值。 */
    char job,channel,direction;
} DebugCommand;
static inline bool DebugProtocol_Number(const char *text,long lo,long hi,long *out)
{
    if(!text||!*text) return false;
    const char *p=text; if(*p=='-') ++p;
    if(!*p) return false;
    for(;*p;++p) if(*p<'0'||*p>'9') return false;
    errno=0; char *end; long n=strtol(text,&end,10);
    if(errno||*end||n<lo||n>hi) return false;
    *out=n; return true;
}
static inline bool DebugProtocol_Parse(const char *line,DebugCommand *out)
{
    if(!line||!out||strlen(line)>190) return false;
    char copy[192]; strcpy(copy,line);
    char *f[13]={copy}; unsigned n=1;
    for(char *p=copy;*p;++p) if(*p==',') {
        if(n==13) return false;
        *p=0; f[n++]=p+1;
    }
    long v; DebugCommand c={0};
    if(n<3||strcmp(f[0],"DBG")||!DebugProtocol_Number(f[1],0,2147483647L,&v)) return false;
    c.id=(uint32_t)v;
    if(n==3) {
        const char *names[]={"STOP","INIT","UNALIGN","STOW","QR","STATUS"};
        const DebugOp ops[]={DBG_STOP,DBG_INIT,DBG_UNALIGN,DBG_STOW,DBG_QR,DBG_STATUS};
        for(unsigned i=0;i<6;++i) if(!strcmp(f[2],names[i])) {
            c.op=ops[i]; if(!c.id&&c.op!=DBG_STOP) return false;
            if(c.op==DBG_INIT) c.base_us=-1; /* 旧INIT不带脉宽，使用固件默认值。 */
            *out=c; return true;
        }
        return false;
    }
    if(!c.id) return false;
    if(n==4&&!strcmp(f[2],"INIT")) {
        if(!DebugProtocol_Number(f[3],500,2500,&v)) return false;
        c.op=DBG_INIT; c.base_us=(int)v;
        *out=c; return true;
    }
    if(n==7&&!strcmp(f[2],"POSE")) c.op=DBG_POSE;
    else if((n==10||n==13)&&!strcmp(f[2],"ARM")) {
        c.op=DBG_ARM;
        if(!DebugProtocol_Number(f[3],1,4,&v)) return false;
        c.zone=(int)v;
        if(strlen(f[4])!=1||!strchr("GP",f[4][0])) return false;
        c.job=f[4][0];
        if(!DebugProtocol_Number(f[9],0,270,&v)) return false;
        c.slot=(int)v;
        c.slot_r=-1;
        if(n==13) {
            if(!DebugProtocol_Number(f[10],0,2500,&v)) return false;
            c.slot_r=(int)v;
            if(!DebugProtocol_Number(f[11],-300,100,&v)) return false;
            c.slot_z=(int)v;
            if(!DebugProtocol_Number(f[12],500,2500,&v)) return false;
            c.slot_base_us=(int)v;
        }
    } else if(n==5&&!strcmp(f[2],"SERVO")) {
        c.op=DBG_SERVO;
        if(strlen(f[3])!=1||!strchr("GTB",f[3][0])) return false;
        c.channel=f[3][0];
        if(!DebugProtocol_Number(f[4],c.channel=='B'?500:0,c.channel=='B'?2500:270,&v)) return false;
        c.amount=(int)v; /* SERVO通道B为us，G/T为度；姿态base_us只表示底座。 */
        *out=c; return true;
    } else if(n==6&&(!strcmp(f[2],"MOVE")||!strcmp(f[2],"TURN"))) {
        c.op=!strcmp(f[2],"MOVE")?DBG_MOVE:DBG_TURN;
        if(strlen(f[3])!=1||!strchr(c.op==DBG_MOVE?"FBLR":"LR",f[3][0])) return false;
        c.direction=f[3][0];
        if(!DebugProtocol_Number(f[4],1,c.op==DBG_MOVE?3000:360,&v)) return false;
        c.amount=(int)v;
        if(!DebugProtocol_Number(f[5],1,2000,&v)) return false;
        c.rpm=(int)v;
        *out=c; return true;
    } else if(n==5&&(!strcmp(f[2],"ALIGN")||!strcmp(f[2],"CENTER")||!strcmp(f[2],"PARALLEL"))) {
        c.op=!strcmp(f[2],"ALIGN")?DBG_ALIGN:!strcmp(f[2],"CENTER")?DBG_CENTER:DBG_PARALLEL;
        if(!DebugProtocol_Number(f[3],1,4,&v)) return false;
        c.zone=(int)v;
        if(!DebugProtocol_Number(f[4],1,666,&v)) return false;
        c.target=(int)v;
        if(c.zone==2||c.zone==3) { if(c.target!=2) return false; }
        else {
            int a=c.target/100,b=c.target/10%10,d=c.target%10;
            if(a<1||a>6||b<1||b>6||d<1||d>6||a==b||b==d||a==d) return false;
        }
        if(c.op==DBG_PARALLEL&&c.zone==1) return false;
        *out=c; return true;
    } else return false;
    unsigned start=c.op==DBG_ARM?5:3;
    if(!DebugProtocol_Number(f[start],0,2500,&v)) return false;
    c.r=(int)v;
    if(!DebugProtocol_Number(f[start+1],-300,100,&v)) return false;
    c.z=(int)v;
    if(!DebugProtocol_Number(f[start+2],500,2500,&v)) return false;
    c.base_us=(int)v;
    if(!DebugProtocol_Number(f[start+3],1,2000,&v)) return false;
    c.rpm=(int)v;
    *out=c; return true;
}
#endif
