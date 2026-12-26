/* 复用v2运动回归，再验证v1额外的停止取消行为。 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type" /* 原测试main依赖C规定的隐式return 0。 */
#define main v2_motion_baseline
#include "../../yundong_partv2/tests/sequential_motion_test.c"
#undef main
#pragma GCC diagnostic pop
static unsigned cancel_calls;
static void cancel_service(void) { tick+=10; if(++cancel_calls==2) Motion_Cancel(); }
int main(void)
{
    v2_motion_baseline();
    fail_arm=false;
    Motion_Init(cancel_service); cancel_calls=0;
    assert(!Motion_MoveAll(1100,-40,1500,MOTION_ARM_RPM));
    assert(Motion_Cancelled()&&Motion_Radial()==0&&Motion_Height()==0);
    Motion_ResetCancel(); cancel_calls=0;
    assert(!Motion_Move('F',1000,MISSION_ROUTE_RPM)&&Motion_Cancelled());
    Motion_ResetCancel(); cancel_calls=0; turn_feedback=fine_feedback=false; yaw_speed=0;
    set_turn_feedback(yaw+90);
    assert(!Motion_Turn('R',90,MISSION_TURN_RPM)&&Motion_Cancelled());
    Motion_ResetCancel(); assert(!Motion_Cancelled());
    puts("PASS: debug STOP interrupts multi-axis wait, chassis wait and IMU turn without committing false arm coordinates");
}
