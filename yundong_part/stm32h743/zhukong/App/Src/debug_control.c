/* v1调试入口：一次只执行一个动作，等待期间继续收串口；STOP可中断等待。 */
#include "debug_control.h"
#include "debug_alignment.h"
#include "debug_protocol.h"
#include "start_link.h"
#include "motion_control.h"
#include "camera_link.h"
#include "imu_link.h"
#include "servo_control.h"
#include "zdt_motor_transport.h"
#include "robot_config.h"
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *uart;
static uint8_t byte;
static volatile uint8_t rx[START_RX_SIZE];
static volatile unsigned head,tail;
static volatile bool fault;
static char frame[192];
static unsigned length;
static bool drop,busy,pending,origin_ready,heading_ready;
static DebugCommand next;
static uint32_t active,last_id;
static unsigned align_zone;
static void receive(void) { if(uart) (void)HAL_UART_Receive_IT(uart,&byte,1); }
void StartLink_Publish(const char *line)
{
    if(uart) (void)HAL_UART_Transmit(uart,(uint8_t *)line,(uint16_t)strlen(line),UART_TX_TIMEOUT_MS);
}
static void status(uint32_t id,const char *state,const char *reason)
{
    char line[120];
    snprintf(line,sizeof(line),"DEBUG,%lu,%s,%s\n",(unsigned long)id,state,reason);
    StartLink_Publish(line);
}
void DebugControl_Report(const char *reason) { status(active,"WORK",reason); }
static void position(void)
{
    uint16_t base_us=0,grip=0,turn=0;
    bool b=ServoControl_GetTarget('B',&base_us),g=ServoControl_GetTarget('G',&grip),t=ServoControl_GetTarget('T',&turn);
    char line[120];
    snprintf(line,sizeof(line),"POS,%ld,%ld,%d,%d,%d,%u\n",(long)Motion_Radial(),(long)Motion_Height(),
             b?(int)base_us:-1,g?(int)grip:-1,t?(int)turn:-1,origin_ready?1U:0U);
    StartLink_Publish(line);
}
void StartLink_Init(UART_HandleTypeDef *command_uart)
{
    uart=command_uart; head=tail=0; fault=false; length=0; drop=false;
    busy=pending=origin_ready=heading_ready=false; active=last_id=0;
    DebugAlignment_Reset(); receive();
}
static void command(void)
{
    DebugCommand c;
    if(!DebugProtocol_Parse(frame,&c)) { status(0,"ERROR","BAD_COMMAND"); return; }
    if(c.op==DBG_STOP) {
        pending=false; origin_ready=heading_ready=false; Motion_Cancel();
        if(!busy) { Motion_Stop(); CameraLink_Idle(); DebugAlignment_Reset(); }
        status(c.id,"STOPPED","STOP_REQUESTED"); return;
    }
    if(c.op==DBG_STATUS) { position(); status(c.id,busy?"BUSY":"DONE","STATUS"); return; }
    if(busy||pending) { status(c.id,"BUSY","ACTION_RUNNING"); return; }
    if(c.id==last_id) { status(c.id,"ERROR","DUPLICATE"); return; }
    bool aligned=DebugAlignment_Active();
    if(aligned&&(c.op==DBG_ALIGN||c.op==DBG_CENTER||c.op==DBG_MOVE||c.op==DBG_TURN))
        { status(c.id,"ERROR","UNALIGN_FIRST"); return; }
    if(c.op==DBG_PARALLEL&&(!aligned||align_zone!=(unsigned)c.zone))
        { status(c.id,"ERROR","CENTER_FIRST"); return; }
    if(c.op==DBG_UNALIGN&&!aligned) { status(c.id,"ERROR","NO_ALIGNMENT"); return; }
    if(!origin_ready&&(c.op==DBG_ARM||c.op==DBG_POSE||c.op==DBG_STOW||c.op==DBG_ALIGN||
       c.op==DBG_CENTER||c.op==DBG_PARALLEL||c.op==DBG_UNALIGN))
        { status(c.id,"ERROR","SET_ORIGIN_FIRST"); return; }
    last_id=c.id; next=c; pending=true;
}
void StartLink_Service(void)
{
    ImuLink_Process(); CameraLink_Process();
    if(!uart) return;
    if(uart->RxState==HAL_UART_STATE_READY) receive();
    if(fault) {
        uint32_t irq=__get_PRIMASK(); __disable_irq(); tail=head; fault=false; __set_PRIMASK(irq);
        length=0; drop=true;
        Motion_Cancel(); pending=false; origin_ready=heading_ready=false;
    }
    unsigned budget=START_RX_SIZE;
    while(budget--&&tail!=head) {
        char c=(char)rx[tail]; tail=(tail+1U)%START_RX_SIZE;
        if(c=='\n') {
            if(!drop) { if(length&&frame[length-1]=='\r') --length; frame[length]=0; command(); }
            length=0; drop=false;
        } else if(!drop) {
            if(length<sizeof(frame)-1) frame[length++]=c; else drop=true;
        }
    }
}
static bool stow(void)
{
    uint16_t base_us;
    return ServoControl_GetTarget('B',&base_us)&&
        Motion_MoveAll(Motion_Radial(),0,base_us,MOTION_STOW_RPM)&&
        Motion_MoveAll(0,0,ARM_STOW_BASE_US,MOTION_STOW_RPM)&&
        Motion_Servo('T',ARM_INITIAL_TURNTABLE,MOTION_TURNTABLE_DPS);
}
static bool arm(const DebugCommand *c)
{
    int32_t slot_r=c->slot_r<0?ARM_SLOT_R:c->slot_r;
    int32_t slot_z=c->slot_r<0?ARM_SLOT_Z:c->slot_z;
    uint16_t slot_base_us=c->slot_r<0?ARM_SLOT_BASE_US:(uint16_t)c->slot_base_us;
    if(!Motion_Servo('T',(uint16_t)c->slot,MOTION_TURNTABLE_DPS)) return false;
    if(c->job=='G') {
        if(!Motion_Servo('G',ARM_GRIP_OPEN,MOTION_GRIPPER_DPS)||
           !Motion_MoveAll(ARM_READY_R,0,(uint16_t)c->base_us,(uint16_t)c->rpm)||
           !Motion_MoveAll(c->r,c->z,(uint16_t)c->base_us,(uint16_t)c->rpm)||
           !Motion_Servo('G',ARM_GRIP_CLOSED,MOTION_GRIPPER_DPS)) return false;
        Motion_Wait(ARM_GRIP_SETTLE_MS);
        if(!Motion_MoveAll(c->r,0,(uint16_t)c->base_us,(uint16_t)c->rpm)||
           !Motion_MoveAll(ARM_READY_R,0,(uint16_t)c->base_us,(uint16_t)c->rpm)||
           !Motion_MoveAll(slot_r,0,slot_base_us,(uint16_t)c->rpm)||
           !Motion_MoveAll(slot_r,slot_z,slot_base_us,(uint16_t)c->rpm)||
           !Motion_Servo('G',ARM_GRIP_OPEN,MOTION_GRIPPER_DPS)) return false;
        Motion_Wait(ARM_RELEASE_SETTLE_MS);
        return Motion_MoveAll(slot_r,0,slot_base_us,(uint16_t)c->rpm)&&
            Motion_Servo('B',c->zone==1?ARM_RAW_RETURN_BASE_US:slot_base_us,MOTION_BASE_TRANSFER_US_PER_S);
    }
    if(!Motion_MoveAll(slot_r,0,slot_base_us,(uint16_t)c->rpm)||
       !Motion_Servo('G',ARM_GRIP_OPEN,MOTION_GRIPPER_DPS)||
       !Motion_MoveAll(slot_r,slot_z,slot_base_us,(uint16_t)c->rpm)||
       !Motion_Servo('G',ARM_GRIP_CLOSED,MOTION_GRIPPER_DPS)) return false;
    Motion_Wait(ARM_GRIP_SETTLE_MS);
    if(!Motion_MoveAll(slot_r,0,slot_base_us,(uint16_t)c->rpm)||
       !Motion_MoveAll(c->r,0,(uint16_t)c->base_us,(uint16_t)c->rpm)||
       !Motion_MoveAll(c->r,c->z,(uint16_t)c->base_us,(uint16_t)c->rpm)||
       !Motion_Servo('G',ARM_GRIP_OPEN,MOTION_GRIPPER_DPS)) return false;
    Motion_Wait(ARM_RELEASE_SETTLE_MS);
    return Motion_MoveAll(c->r,0,(uint16_t)c->base_us,(uint16_t)c->rpm)&&
        Motion_MoveAll(ARM_READY_R,0,(uint16_t)c->base_us,(uint16_t)c->rpm);
}
static bool execute(const DebugCommand *c)
{
    TaskVision vision;
    if(c->op==DBG_INIT) {
        Motion_Init(StartLink_Service); DebugAlignment_Reset(); heading_ready=false;
        uint16_t base_us=c->base_us<0?ARM_INITIAL_BASE_US:(uint16_t)c->base_us;
        origin_ready=ServoControl_SetTarget('G',ARM_INITIAL_GRIP)&&
            ServoControl_SetTarget('B',base_us)&&ServoControl_SetTarget('T',ARM_INITIAL_TURNTABLE);
        return origin_ready;
    }
    if(c->op==DBG_QR) {
        if(!CameraLink_Wait(TASK_QR,0,&vision)) return false;
        char line[96]; snprintf(line,sizeof(line),"TASK,%lu,%s\n",(unsigned long)c->id,vision.text);
        StartLink_Publish(line); return true;
    }
    if(c->op==DBG_SERVO) return ServoControl_SetTarget(c->channel,(uint16_t)c->amount);
    if(c->op==DBG_MOVE||c->op==DBG_TURN) {
        if(DebugAlignment_Active()) return false;
        if(c->op==DBG_MOVE) return Motion_Move(c->direction,(float)c->amount,(uint16_t)c->rpm);
        if(!heading_ready) heading_ready=Motion_Reference();
        return heading_ready&&Motion_Turn(c->direction,(float)c->amount,(uint16_t)c->rpm);
    }
    if(!origin_ready) { DebugControl_Report("SET_ORIGIN_FIRST"); return false; }
    if(c->op==DBG_POSE) return Motion_MoveAll(c->r,c->z,(uint16_t)c->base_us,(uint16_t)c->rpm);
    if(c->op==DBG_ARM) return arm(c);
    if(c->op==DBG_STOW) return stow();
    if(c->op==DBG_UNALIGN) return stow()&&DebugAlignment_Undo();
    TaskVisionKind kind=c->zone==1?TASK_TABLE:c->zone==4?TASK_OCCUPIED:TASK_RING;
    if(c->op==DBG_PARALLEL) return align_zone==(unsigned)c->zone&&DebugAlignment_Parallel(kind,(unsigned)c->target);
    if(c->op==DBG_ALIGN||c->op==DBG_CENTER) {
        if(!DebugAlignment_Center(kind,(unsigned)c->target)) return false;
        align_zone=(unsigned)c->zone;
        return c->op==DBG_CENTER||kind==TASK_TABLE||DebugAlignment_Parallel(kind,(unsigned)c->target);
    }
    return false;
}
void StartLink_Tick(void)
{
    if(busy||!pending) return;
    DebugCommand c=next; pending=false; busy=true; active=c.id; Motion_ResetCancel();
    status(active,"ACCEPTED","DEBUG_ACTION");
    bool ok=execute(&c);
    if(!ok||Motion_Cancelled()) {
        Motion_Stop(); origin_ready=heading_ready=false; DebugAlignment_Reset();
    }
    CameraLink_Idle();
    status(active,Motion_Cancelled()?"STOPPED":ok?"DONE":"ERROR",Motion_Cancelled()?"CANCELLED":ok?"OK":"COMMAND_FAILED");
    position(); busy=false; active=0;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u)
{
    if(ZDT_Motor_RxCallback(u)||ImuLink_RxCallback(u)||CameraLink_RxCallback(u)) return;
    if(u!=uart) return;
    unsigned n=(head+1U)%START_RX_SIZE;
    if(n==tail) fault=true; else { rx[head]=byte; head=n; }
    receive();
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
    if(ZDT_Motor_ErrorCallback(u)||ImuLink_ErrorCallback(u)||CameraLink_ErrorCallback(u)) return;
    if(u!=uart) return;
    fault=true;
    __HAL_UART_CLEAR_OREFLAG(u); __HAL_UART_CLEAR_NEFLAG(u); __HAL_UART_CLEAR_FEFLAG(u);
    receive();
}
