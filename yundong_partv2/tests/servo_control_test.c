#include <assert.h>
#include <stdio.h>
#include "servo_control.h"
static uint32_t tick,base_pulse,grip_pulse,turn_pulse,starts;
static TIM_HandleTypeDef *scheduler;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *c,uint32_t *latency)
{ c->APB1CLKDivider=c->APB2CLKDivider=2; *latency=4; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 120000000; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 120000000; }
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *t) { scheduler=t; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t) { assert(t==scheduler); return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t c)
{ (void)t; (void)c; ++starts; return HAL_OK; }
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *t) { HAL_TIM_PeriodElapsedCallback(t); }
void Host_SetCompare(TIM_HandleTypeDef *t,uint32_t channel,uint32_t value)
{
    assert(value>=500&&value<=2500);
    if(t->Instance==TIM1) { assert(channel==TIM_CHANNEL_1); turn_pulse=value; }
    else { assert(t->Instance==TIM3); if(channel==TIM_CHANNEL_1) base_pulse=value; else grip_pulse=value; }
}
int main(void)
{
    TIM_HandleTypeDef t1={.Instance=TIM1,.Init={.Prescaler=239,.Period=19999}};
    TIM_HandleTypeDef t3={.Instance=TIM3,.Init={.Prescaler=0,.Period=65535}};
    uint16_t value;
    assert(!ServoControl_Init(&t1,&t3));
    t3.Init.Prescaler=239; t3.Init.Period=19999;
    assert(ServoControl_Init(&t1,&t3)&&!starts);
    assert(!ServoControl_GetTarget('B',&value)&&!ServoControl_MoveTo('B',1000,100));
    assert(!ServoControl_SetTarget('B',499)&&!ServoControl_SetTarget('B',2501)&&!starts);
    const uint16_t pulses[]={500,833,1000,1244,1444,1500,1661,2500};
    for(unsigned i=0;i<sizeof(pulses)/sizeof(*pulses);++i) {
        assert(ServoControl_SetTarget('B',pulses[i])&&base_pulse==pulses[i]);
        assert(ServoControl_GetTarget('B',&value)&&value==pulses[i]);
    }
    assert(starts==1); /* B是原样写CCR，不能再次用角度公式映射。 */
    assert(ServoControl_SetTarget('G',0)&&grip_pulse==500);
    assert(ServoControl_SetTarget('T',270)&&turn_pulse==2500);
    assert(!ServoControl_SetTarget('G',271)&&!ServoControl_SetTarget('T',271));
    assert(!ServoControl_SetTarget('X',1500));
    assert(ServoControl_SetTarget('B',1000)&&ServoControl_MoveTo('B',2000,1000));
    tick=500; ServoControl_TimerIRQ(); assert(base_pulse==1500);
    tick=1000; ServoControl_TimerIRQ(); assert(base_pulse==2000);
    assert(ServoControl_GetTarget('B',&value)&&value==2000);
    assert(!ServoControl_MoveTo('B',499,1000)&&!ServoControl_MoveTo('B',2501,1000));
    assert(ServoControl_MoveTo('B',500,1000));
    tick=1500; ServoControl_TimerIRQ(); assert(base_pulse==1250);
    ServoControl_Cancel('B'); tick=2000; ServoControl_TimerIRQ(); assert(base_pulse==1250);
    assert(grip_pulse==500&&turn_pulse==2500);
    puts("PASS: base PWM 500..2500us reaches CCR unchanged, bounds, startup-off, pulse interpolation/cancel, G/T degree mapping and timer configuration");
}
