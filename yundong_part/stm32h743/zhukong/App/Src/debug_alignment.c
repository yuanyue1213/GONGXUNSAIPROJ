/* 与v2相同：原料粗调/搜索+精调，其余中心精调后平行，先恢复角度再返回。 */
#include "debug_alignment.h"
#include "debug_control.h"
#include "motion_control.h"
#include "camera_link.h"
#include "robot_config.h"
#include <math.h>
static TaskVision reply;
static bool aligned,record_alignment,parallel_recorded;
static float align_forward,align_left,parallel_yaw;
static void report(const char *state,const char *reason) { (void)state; DebugControl_Report(reason); }
static bool align_move(char direction,float mm,uint16_t rpm)
{
    if(!Motion_MoveAt(direction,mm,rpm,MISSION_ALIGN_ACCEL)) return false;
    if(record_alignment) {
        if(direction=='F') align_forward+=mm;
        if(direction=='B') align_forward-=mm;
        if(direction=='L') align_left+=mm;
        if(direction=='R') align_left-=mm;
    }
    return true;
}
void DebugAlignment_Reset(void) { aligned=record_alignment=parallel_recorded=false; align_forward=align_left=0; }
bool DebugAlignment_Active(void) { return aligned; }
static bool align_axis(float mm,char positive,uint16_t rpm)
{
    if(mm==0.0f) return true;
    char opposite=positive=='F'?'B':positive=='B'?'F':positive=='L'?'R':'L';
    return align_move(mm>0?positive:opposite,fabsf(mm),rpm);
}
static bool align_xy(float x,float y,uint16_t rpm)
{
    /* 以车体轴为顺序：先前后，再左右；每轴函数等待运动结束后才返回。
     * 即使以后调整相机安装方向，也不把图像 X 固定当作第一轴。 */
    if(MISSION_IMAGE_RIGHT_DIRECTION=='F'||MISSION_IMAGE_RIGHT_DIRECTION=='B')
        return align_axis(x,MISSION_IMAGE_RIGHT_DIRECTION,rpm)&&align_axis(y,MISSION_IMAGE_DOWN_DIRECTION,rpm);
    return align_axis(y,MISSION_IMAGE_DOWN_DIRECTION,rpm)&&align_axis(x,MISSION_IMAGE_RIGHT_DIRECTION,rpm);
}
static bool align_coarse(TaskVisionKind kind,unsigned target,uint16_t rpm)
{
    unsigned search_step=0;
    float search_forward=0,search_left=0;
    for(;;) {
        bool ok=CameraLink_Observe(kind,target,&reply);
        if(!ok) return false;
        CameraLink_Idle();
        if(reply.kind!=TASK_NONE) break;
        /* 只在粗调收到明确 NONE 后移动。通信无回复不会被当作没看到目标。 */
        report("WORK","SEARCH");
        /* 目标相对搜索起点：(+100,0)、(-100,0)、(0,+50)、(0,-50)。
         * 先前后、再左右；到达完整目标后重新识别，不在换轴途中识别。 */
        float target_forward=search_step==0U?MISSION_ALIGN_SEARCH_FORWARD_MM:
            search_step==1U?-MISSION_ALIGN_SEARCH_FORWARD_MM:0;
        float target_left=search_step==2U?MISSION_ALIGN_SEARCH_LATERAL_MM:
            search_step==3U?-MISSION_ALIGN_SEARCH_LATERAL_MM:0;
        if(!align_axis(target_forward-search_forward,'F',rpm)) return false;
        if(!align_axis(target_left-search_left,'L',rpm)) return false;
        search_forward=target_forward;
        search_left=target_left;
        search_step=(search_step+1U)%4U;
    }
    /* 同一帧算出两轴距离，依次移动；完成后由下一次请求重新识别。 */
    float x=(reply.center.x-MISSION_TARGET_X)*MISSION_ALIGN_MM_PER_PIXEL;
    float y=(reply.center.y-MISSION_TARGET_Y)*MISSION_ALIGN_MM_PER_PIXEL;
    if(kind==TASK_TABLE) {
        /* 原料粗调：图像偏差只决定方向，车体前后/左右使用固定步长。
         * 后续精调按像素偏差换算距离。 */
        bool x_forward=MISSION_IMAGE_RIGHT_DIRECTION=='F'||MISSION_IMAGE_RIGHT_DIRECTION=='B';
        if(x!=0.0f) x=copysignf(x_forward?RAW_COARSE_FORWARD_MM:RAW_COARSE_LATERAL_MM,x);
        if(y!=0.0f) y=copysignf(x_forward?RAW_COARSE_LATERAL_MM:RAW_COARSE_FORWARD_MM,y);
    }
    return align_xy(x,y,rpm);
}
static bool align_fine(TaskVisionKind kind,unsigned target)
{
    /* 每次修正后重新识别，包括最后一次；末帧同时刷新码垛工位锚点。
     * 两轴达标提前结束；达到修正次数上限后，沿当前位置继续任务。 */
    for(unsigned moves=0;;++moves) {
        if(!CameraLink_Wait(kind,target,&reply)) return false;
        CameraLink_Idle();
        float x=reply.center.x-MISSION_TARGET_X;
        float y=reply.center.y-MISSION_TARGET_Y;
        if(fabsf(x)<=MISSION_ALIGN_FINE_TOLERANCE_PX) x=0;
        if(fabsf(y)<=MISSION_ALIGN_FINE_TOLERANCE_PX) y=0;
        if(x==0&&y==0) return true;
        if(moves>=MISSION_ALIGN_FINE_MAX_MOVES) return true;
        if(!align_xy(x*MISSION_ALIGN_MM_PER_PIXEL,y*MISSION_ALIGN_MM_PER_PIXEL,
                     MISSION_ALIGN_FINE_RPM)) return false;
    }
}
bool DebugAlignment_Center(TaskVisionKind kind,unsigned target)
{
    if(aligned||(kind!=TASK_TABLE&&kind!=TASK_RING&&kind!=TASK_OCCUPIED)) return false;
    DebugAlignment_Reset(); aligned=record_alignment=true;
    report("WORK","ALIGN");
    bool ok=Motion_Servo('B',ARM_ALIGN_BASE_US,MOTION_BASE_ALIGN_US_PER_S);
    if(ok&&kind==TASK_TABLE) ok=align_coarse(kind,target,MISSION_ALIGN_COARSE_RPM);
    if(ok) ok=align_fine(kind,target);
    record_alignment=false;
    return ok;
}
bool DebugAlignment_Undo(void)
{
    if(!aligned) return false;
    record_alignment=false;
    report("WORK","UNALIGN");
    /* 校准顺序为中心、平行；逆序撤销，先恢复记录的原车头方向。 */
    if(parallel_recorded&&!Motion_RestoreYaw(parallel_yaw,PARALLEL_RPM)) return false;
    /* 位移一直保留在中心校准时的车体坐标，先撤销左右、再撤销前后。 */
    if(!align_axis(-align_left,'L',MISSION_UNALIGN_RPM)) return false;
    if(!align_axis(-align_forward,'F',MISSION_UNALIGN_RPM)) return false;
    aligned=false;
    parallel_recorded=false;
    align_forward=align_left=0;
    return true;
}
/* 先中心精调，再校平行；保留原朝向，UNALIGN先恢复朝向再撤销平移。 */
bool DebugAlignment_Parallel(TaskVisionKind kind,unsigned target)
{
    if(!aligned||!Motion_Servo('B',ARM_ALIGN_BASE_US,MOTION_BASE_ALIGN_US_PER_S)) return false;
    if(kind!=TASK_RING&&kind!=TASK_OCCUPIED) return false;
    float start_yaw=Motion_Yaw();
    if(!parallel_recorded) parallel_yaw=start_yaw;
    report("WORK","PARALLEL");
    unsigned moves=0;
    while(moves<PARALLEL_MAX_MOVES) {
        if(!CameraLink_Observe(TASK_PARALLEL,target,&reply)) return false;
        CameraLink_Idle();
        if(reply.kind==TASK_NONE) continue;
        const TaskPoint *p=reply.rings;
        if(p[1].x<=p[0].x||p[2].x<=p[1].x||p[2].x-p[0].x<PARALLEL_MIN_SPAN_PX) continue;
        double sx=0,sy=0,sxx=0,sxy=0;
        float lo=p[0].y,hi=p[0].y;
        for(unsigned i=0;i<3;++i) {
            sx+=p[i].x; sy+=p[i].y; sxx+=(double)p[i].x*p[i].x; sxy+=(double)p[i].x*p[i].y;
            lo=fminf(lo,p[i].y); hi=fmaxf(hi,p[i].y);
        }
        double slope=(3*sxy-sx*sy)/(3*sxx-sx*sx);
        bool valid=true;
        for(unsigned i=0;i<3;++i)
            if(fabs(p[i].y-(sy/3+slope*(p[i].x-sx/3)))>PARALLEL_MAX_RESIDUAL_PX) valid=false;
        if(!valid) continue;
        if(hi-lo<=PARALLEL_Y_TOLERANCE_PX||slope==0) break;
        bool fine=fabs(slope)<=PARALLEL_FINE_SLOPE;
        /* 每次按本帧剩余倾角修正，下一次测量自然成为残差补偿；不累积旧角度。 */
        float degrees=(float)atan(slope)*57.295779513f*PARALLEL_ANGLE_GAIN;
        degrees=fmaxf(-PARALLEL_MAX_ANGLE_DEG,fminf(PARALLEL_MAX_ANGLE_DEG,degrees));
        if(PARALLEL_REVERSE) degrees=-degrees;
        if(!Motion_TurnFine(degrees,fine?PARALLEL_FINE_RPM:PARALLEL_RPM)) return false;
        ++moves;
        Motion_Wait(PARALLEL_SETTLE_MS);
    }
    /* 不旋转位移记录；去校准时先恢复parallel_yaw，再使用原坐标返回。 */
    if(moves) parallel_recorded=true;
    /* 视觉微调不重设路线航向参考，下一次路线转向仍按初始角度累计。 */
    return true;
}
