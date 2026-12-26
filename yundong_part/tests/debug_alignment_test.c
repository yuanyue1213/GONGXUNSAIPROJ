#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "debug_alignment.h"
#include "robot_config.h"
static float forward,left,yaw,original_yaw;
static unsigned fine_reads,coarse_reads,parallel_reads,turns,restores,yaw_reads,undo_moves;
static bool undoing,fail_restore,turn_started;
static char order[16]; static unsigned used;
void DebugControl_Report(const char *s) { if(!strcmp(s,"UNALIGN")) { undoing=true; used=0; order[0]=0; } }
static void record(char c) { assert(used<15); order[used++]=c; order[used]=0; }
bool Motion_MoveAt(char d,float mm,uint16_t rpm,uint8_t acceleration)
{
    assert(rpm==200&&acceleration==30);
    if(undoing) {
        assert(fabsf(yaw-original_yaw)<.001f); record(d); ++undo_moves;
    }
    float df=d=='F'?mm:d=='B'?-mm:0,dl=d=='L'?mm:d=='R'?-mm:0;
    float a=(yaw-original_yaw)*.01745329252f;
    forward+=cosf(a)*df+sinf(a)*dl; left+=-sinf(a)*df+cosf(a)*dl;
    return true;
}
bool Motion_Servo(char c,uint16_t a,uint16_t speed) { assert(c=='B'&&a==1500&&speed==2000); return true; }
float Motion_Yaw(void) { ++yaw_reads; return yaw; }
bool Motion_TurnFine(float degrees,uint16_t rpm)
{ assert(rpm==10||rpm==5); yaw+=degrees+.03f; turn_started=true; ++turns; return true; }
bool Motion_RestoreYaw(float target,uint16_t rpm)
{
    assert(undoing&&turn_started&&target==original_yaw&&rpm==10&&undo_moves==0);
    ++restores; record('Y');
    if(fail_restore) return false;
    yaw=target; return true;
}
void Motion_Wait(uint32_t ms) { assert(ms==PARALLEL_SETTLE_MS); }
void CameraLink_Idle(void) {}
bool CameraLink_Observe(TaskVisionKind kind,unsigned target,TaskVision *v)
{
    memset(v,0,sizeof(*v)); v->kind=kind; v->target=target;
    if(kind==TASK_TABLE) { ++coarse_reads; v->center=(TaskPoint){266,170}; }
    else {
        assert(kind==TASK_PARALLEL); ++parallel_reads;
        v->rings[0]=(TaskPoint){100,150}; v->rings[1]=(TaskPoint){200,parallel_reads==1?160:150};
        v->rings[2]=(TaskPoint){300,parallel_reads==1?170:150};
    }
    return true;
}
bool CameraLink_Wait(TaskVisionKind kind,unsigned target,TaskVision *v)
{
    memset(v,0,sizeof(*v)); v->kind=kind; v->target=target;
    v->center=++fine_reads==1?(TaskPoint){260,162}:(TaskPoint){256,160}; return true;
}
static void reset(void)
{
    DebugAlignment_Reset(); forward=left=0; yaw=original_yaw=22;
    fine_reads=coarse_reads=parallel_reads=turns=restores=yaw_reads=undo_moves=0;
    undoing=fail_restore=turn_started=false;
}
int main(void)
{
    for(unsigned zone=0;zone<3;++zone) {
        reset(); TaskVisionKind kind=zone==0?TASK_TABLE:zone==1?TASK_RING:TASK_OCCUPIED;
        unsigned target=kind==TASK_RING?2:123;
        assert(DebugAlignment_Center(kind,target)&&DebugAlignment_Active());
        assert(coarse_reads==(kind==TASK_TABLE?1U:0U)&&fine_reads==2);
        float f=forward,l=left;
        if(kind!=TASK_TABLE) {
            assert(DebugAlignment_Parallel(kind,target)&&turns==1);
            assert(forward==f&&left==l); /* 校平行不改变原坐标位移记录。 */
        }
        assert(DebugAlignment_Undo()&&!DebugAlignment_Active());
        assert(fabsf(forward)<.001f&&fabsf(left)<.001f&&fabsf(yaw-original_yaw)<.001f);
        if(kind==TASK_TABLE) assert(!restores&&!yaw_reads&&strcmp(order,"RF")==0);
        else assert(restores==1&&order[0]=='Y'&&strcmp(order+1,"RF")==0);
    }
    reset(); assert(DebugAlignment_Center(TASK_RING,2)); assert(DebugAlignment_Parallel(TASK_RING,2));
    fail_restore=true; float f=forward,l=left;
    assert(!DebugAlignment_Undo()&&undo_moves==0&&forward==f&&left==l&&DebugAlignment_Active());
    puts("PASS: v2 raw/ring/occupied calibration, original coordinate offsets, yaw-before-translation undo and restore failure prevents motion");
}
