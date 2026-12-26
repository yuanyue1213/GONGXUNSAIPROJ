#include <assert.h>
#include <stdio.h>
#include "debug_protocol.h"
int main(void)
{
    DebugCommand c;
    assert(DebugProtocol_Parse("DBG,0,STOP",&c)&&c.op==DBG_STOP);
    assert(DebugProtocol_Parse("DBG,1,INIT",&c)&&c.op==DBG_INIT&&c.base_us==-1);
    assert(DebugProtocol_Parse("DBG,1,INIT,500",&c)&&c.op==DBG_INIT&&c.base_us==500);
    assert(DebugProtocol_Parse("DBG,1,INIT,2500",&c)&&c.op==DBG_INIT&&c.base_us==2500);
    assert(DebugProtocol_Parse("DBG,2,POSE,1100,-40,1500,2000",&c)&&c.r==1100&&c.z==-40&&c.base_us==1500&&c.rpm==2000);
    assert(DebugProtocol_Parse("DBG,3,ARM,4,P,1850,-60,1244,1500,240",&c)&&c.zone==4&&c.job=='P'&&c.slot==240&&c.slot_r==-1);
    assert(DebugProtocol_Parse("DBG,3,ARM,2,G,1190,-126,1444,2000,120,225,-17,917",&c)&&
           c.slot_r==225&&c.slot_z==-17&&c.slot_base_us==917&&c.r==1190&&c.base_us==1444);
    assert(DebugProtocol_Parse("DBG,3,ARM,2,P,1190,-126,1444,2000,0,0,100,2500",&c)&&c.slot_r==0);
    assert(DebugProtocol_Parse("DBG,4,ALIGN,1,156",&c)&&c.target==156);
    assert(DebugProtocol_Parse("DBG,5,ALIGN,2,2",&c));
    assert(DebugProtocol_Parse("DBG,6,PARALLEL,3,2",&c));
    assert(DebugProtocol_Parse("DBG,7,CENTER,4,651",&c));
    assert(DebugProtocol_Parse("DBG,8,SERVO,B,2500",&c)&&c.amount==2500);
    assert(DebugProtocol_Parse("DBG,8,SERVO,G,30",&c)&&c.amount==30);
    assert(DebugProtocol_Parse("DBG,8,SERVO,T,120",&c)&&c.amount==120);
    assert(DebugProtocol_Parse("DBG,9,MOVE,F,3000,300",&c));
    assert(DebugProtocol_Parse("DBG,2147483647,TURN,L,90,150",&c));
    const char *bad[]={"START,1","DBG,0,INIT","DBG,2147483648,INIT","DBG,1,INIT,x",
        "DBG,1,SERVO,B,180","DBG,1,SERVO,B,499","DBG,1,SERVO,B,2501",
        "DBG,1,POSE,1100,-40,180,2000","DBG,1,INIT,90",
        "DBG,0,INIT,1000","DBG,1,INIT,499","DBG,1,INIT,2501","DBG,1,INIT,90.0","DBG,1,INIT,1000,0",
        "DBG,1,POSE,110.5,0,1500,300","DBG,1,POSE,2501,0,1500,300","DBG,1,POSE,0,-301,500,300",
        "DBG,1,POSE,0,0,2501,300","DBG,1,POSE,0,0,500,2001","DBG,1,ARM,4,P,1100,-60,1500,2000,271",
        "DBG,1,ARM,5,P,0,0,500,300,0","DBG,1,SERVO,T,271","DBG,1,PARALLEL,1,123",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,-1,-10,833",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,2501,-10,833",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,150,-301,833",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,150,-10,2501",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,150,-10",
        "DBG,1,ARM,2,G,1190,-126,1444,2000,120,150,-10,833,0",
        "DBG,1,ALIGN,4,111","DBG,1,ALIGN,4,127","DBG,1,ALIGN,2,123","DBG,1,MOVE,X,10,300",
        "DBG,1,TURN,L,0,150","DBG,1,STATUS,","DBG,1,POSE,0,0,0,300\nDBG,2,STOP"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);++i) assert(!DebugProtocol_Parse(bad[i],&c));
    puts("PASS: debug command boundaries, units, area/job/slot validation, invalid frames and no autonomous START");
}
