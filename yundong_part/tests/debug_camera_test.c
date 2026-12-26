#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type" /* 原测试main依赖C规定的隐式return 0。 */
#define main v2_camera_baseline
#include "../../yundong_partv2/tests/camera_link_test.c"
#undef main
#pragma GCC diagnostic pop
static bool cancelled;
bool Motion_Cancelled(void) { return cancelled; }
static void cancel_service(void) { tick+=100; if(++service_count==3) cancelled=true; CameraLink_Process(); }
int main(void)
{
    v2_camera_baseline();
    CameraLink_Init(&uart,cancel_service); service_count=0;
    TaskVision v;
    assert(!CameraLink_Wait(TASK_QR,0,&v)&&cancelled&&service_count==3);
    assert(!CameraLink_Wait(TASK_RING,2,&v));
    cancelled=false; CameraLink_Init(&uart,service);
    const char *qr[]={"VISION,1,QR,123+321+132+312\n",NULL}; replies(qr);
    assert(CameraLink_Wait(TASK_QR,0,&v)&&v.kind==TASK_QR);
    puts("PASS: STOP breaks a silent camera wait, rejects reentry while cancelled and allows a fresh request after reset");
}
