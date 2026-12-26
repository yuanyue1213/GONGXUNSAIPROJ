#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "start_link.h"
#include "motion_control.h"
#include "debug_alignment.h"
#include "servo_control.h"
#include "imu_link.h"
#include "zdt_motor_transport.h"
#include "robot_config.h"
static UART_HandleTypeDef uart;
static uint8_t *rx;
static bool cancelled,aligned,inject_busy,inject_stop,camera_stop;
static unsigned moves,stops,centers,parallels,undos;
static unsigned path_count;
static int32_t path[20][3];
static int32_t radial,height;
static uint16_t angles[3];
static char output[8192];
static void feed(const char *s) { while(*s) { *rx=(uint8_t)*s++; HAL_UART_RxCpltCallback(&uart); } }
static void run(const char *s) { output[0]=0; path_count=0; feed(s); StartLink_Service(); StartLink_Tick(); }
static bool visited(int32_t r,int32_t z,int32_t b)
{
    for(unsigned i=0;i<path_count;++i) if(path[i][0]==r&&path[i][1]==z&&path[i][2]==b) return true;
    return false;
}
uint32_t HAL_GetTick(void) { return 0; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{ assert(u==&uart&&n==1); rx=p; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t timeout)
{ (void)timeout; assert(u==&uart&&strlen(output)+n<sizeof(output)); strncat(output,(char *)p,n); return HAL_OK; }
void ImuLink_Process(void) {}
void CameraLink_Process(void) {}
void CameraLink_Idle(void) {}
bool ZDT_Motor_RxCallback(UART_HandleTypeDef *u) { (void)u; return false; }
bool ZDT_Motor_ErrorCallback(UART_HandleTypeDef *u) { (void)u; return false; }
bool ImuLink_RxCallback(UART_HandleTypeDef *u) { (void)u; return false; }
bool ImuLink_ErrorCallback(UART_HandleTypeDef *u) { (void)u; return false; }
bool CameraLink_RxCallback(UART_HandleTypeDef *u) { (void)u; return false; }
bool CameraLink_ErrorCallback(UART_HandleTypeDef *u) { (void)u; return false; }
void Motion_Init(MotionService service) { assert(service==StartLink_Service); radial=height=0; cancelled=false; }
void Motion_Cancel(void) { cancelled=true; }
void Motion_ResetCancel(void) { cancelled=false; }
bool Motion_Cancelled(void) { return cancelled; }
void Motion_Stop(void) { ++stops; }
static unsigned index_of(char c) { return c=='B'?0:c=='G'?1:2; }
bool ServoControl_SetTarget(char c,uint16_t a) { angles[index_of(c)]=a; return true; }
bool ServoControl_GetTarget(char c,uint16_t *a) { *a=angles[index_of(c)]; return true; }
bool Motion_Servo(char c,uint16_t a,uint16_t speed) { assert(speed); return !cancelled&&ServoControl_SetTarget(c,a); }
void Motion_Wait(uint32_t ms) { (void)ms; }
int32_t Motion_Radial(void) { return radial; }
int32_t Motion_Height(void) { return height; }
bool Motion_MoveAll(int32_t r,int32_t z,uint16_t b,uint16_t rpm)
{
    assert(rpm); ++moves;
    assert(path_count<20); path[path_count][0]=r; path[path_count][1]=z; path[path_count++][2]=b;
    if(inject_busy) { inject_busy=false; feed("DBG,999,POSE,0,0,500,300\n"); StartLink_Service(); }
    if(inject_stop) { inject_stop=false; feed("DBG,0,STOP\n"); StartLink_Service(); }
    if(cancelled) return false;
    radial=r; height=z; angles[0]=b; return true;
}
bool Motion_Move(char d,float mm,uint16_t rpm) { (void)d; (void)mm; (void)rpm; ++moves; return true; }
bool Motion_Reference(void) { return true; }
bool Motion_Turn(char d,float deg,uint16_t rpm) { (void)d; (void)deg; (void)rpm; return true; }
void DebugAlignment_Reset(void) { aligned=false; }
bool DebugAlignment_Active(void) { return aligned; }
bool DebugAlignment_Center(TaskVisionKind k,unsigned t) { assert(t&&(k==TASK_TABLE||k==TASK_RING||k==TASK_OCCUPIED)); ++centers; aligned=true; return true; }
bool DebugAlignment_Parallel(TaskVisionKind k,unsigned t) { assert(aligned&&t&&k!=TASK_TABLE); ++parallels; return true; }
bool DebugAlignment_Undo(void) { assert(aligned&&radial==0&&height==0&&angles[0]==1500); ++undos; aligned=false; return true; }
bool CameraLink_Wait(TaskVisionKind kind,unsigned target,TaskVision *v)
{
    assert(kind==TASK_QR&&target==0);
    if(camera_stop) { feed("DBG,0,STOP\n"); StartLink_Service(); return !cancelled; }
    strcpy(v->text,"123+321+132+312"); return true;
}
int main(void)
{
    StartLink_Init(&uart); StartLink_Service(); StartLink_Tick(); assert(!moves&&!stops);
    run("DBG,1,POSE,1100,-40,1500,2000\n"); assert(strstr(output,"SET_ORIGIN_FIRST")&&!moves);
    run("DBG,2,INIT\n"); assert(strstr(output,"DONE")&&radial==0&&height==0&&angles[0]==1000&&angles[1]==15&&angles[2]==0);
    inject_busy=true; run("DBG,3,POSE,1100,-40,1500,2000\n");
    assert(strstr(output,"BUSY")&&strstr(output,"DONE")&&moves==1&&radial==1100&&height==-40);
    run("DBG,3,POSE,0,0,500,300\n"); assert(strstr(output,"DUPLICATE")&&moves==1);
    run("DBG,4,ARM,1,G,1100,-40,1500,2000,120\n"); assert(strstr(output,"DONE")&&radial==150&&height==0&&angles[0]==1500&&angles[2]==120);
    run("DBG,5,ARM,2,P,1200,-126,1444,2000,240\n"); assert(strstr(output,"DONE")&&radial==110&&height==0&&angles[0]==1444&&angles[2]==240);
    run("DBG,6,ARM,3,G,1190,-126,1444,2000,0\n"); assert(strstr(output,"DONE")&&radial==150&&angles[0]==833);
    run("DBG,7,ARM,4,P,1200,-66,1444,2000,0\n"); assert(strstr(output,"DONE")&&radial==110&&height==0);
    run("DBG,8,ALIGN,1,123\n"); assert(centers==1&&parallels==0);
    unsigned before=moves;
    run("DBG,9,MOVE,F,100,300\n"); assert(strstr(output,"UNALIGN_FIRST")&&moves==before&&aligned);
    run("DBG,10,UNALIGN\n"); assert(undos==1&&!aligned&&strstr(output,"DONE"));
    run("DBG,11,ALIGN,2,2\n"); assert(centers==2&&parallels==1);
    run("DBG,12,UNALIGN\n"); assert(undos==2);
    inject_stop=true; run("DBG,13,POSE,1100,-40,1500,2000\n"); assert(strstr(output,"CANCELLED")&&stops==1);
    before=moves; run("DBG,14,POSE,0,0,1000,300\n"); assert(strstr(output,"SET_ORIGIN_FIRST")&&moves==before);
    camera_stop=true; run("DBG,15,QR\n"); assert(strstr(output,"CANCELLED")&&stops==2);
    camera_stop=false; run("DBG,16,QR\n"); assert(strstr(output,"TASK,16,123+321+132+312")&&strstr(output,"DONE"));
    run("DBG,17,INIT,500\n"); assert(strstr(output,"DONE")&&radial==0&&height==0&&angles[0]==500&&angles[1]==15&&angles[2]==0);
    run("DBG,18,INIT,2500\n"); assert(strstr(output,"DONE")&&angles[0]==2500);
    run("DBG,19,ARM,2,G,1190,-126,1444,2000,120,225,-17,917\n");
    assert(strstr(output,"DONE")&&radial==225&&height==0&&angles[0]==917&&angles[2]==120);
    assert(visited(225,-17,917)&&visited(225,0,917)&&visited(1190,-126,1444));
    run("DBG,20,ARM,2,P,1200,-126,1444,2000,240,320,-22,944\n");
    assert(strstr(output,"DONE")&&radial==110&&height==0&&angles[2]==240);
    assert(visited(320,-22,944)&&visited(320,0,944)&&visited(1200,-126,1444));
    run("DBG,21,ARM,1,G,1100,-40,1500,2000,0,0,-20,1000\n");
    assert(strstr(output,"DONE")&&radial==0&&angles[0]==1500&&visited(0,-20,1000));
    puts("PASS: debug UART dispatch, no automatic motion, origin gate, single arm jobs, busy/duplicate rejection, alignment guards and STOP during motion/camera wait");
}
