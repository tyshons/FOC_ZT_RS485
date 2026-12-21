/* Test production controller with synthetic measurements and no timer output. */
#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "ssi.h"
#define __TIM_H__
#define __ADC_H__
#define SLAVE_APP_H
#define LOCAL_AXIS FOC_AXIS_FY
#define __get_PRIMASK() 0
#define __disable_irq()
#define __enable_irq()
#define SystemCoreClock 170000000U
#define DWT_CTRL_CYCCNTENA_Msk 1
#define CoreDebug_DEMCR_TRCENA_Msk 1
static struct { uint32_t CTRL, CYCCNT, DEMCR; } counter;
#define DWT (&counter)
#define CoreDebug (&counter)
typedef struct {struct {uint32_t Period;} Init;} TIM_HandleTypeDef;
static TIM_HandleTypeDef htim1={{4249}};
typedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;
static uint32_t tick, writes, stops;
static EncoderSample sample;
static float g_adc_current_sp[3], g_adc_vbus_sp;
static uint8_t g_adc_calibrated_sp=1;
#define __HAL_TIM_SET_COMPARE(timer,channel,value) (++writes)
#define __HAL_TIM_SET_COUNTER(timer,v) ((void)(timer))
#define HAL_TIM_PWM_Stop(timer,channel) (++stops)
#define HAL_TIMEx_PWMN_Stop(timer,channel) (++stops)
#define HAL_TIM_PWM_Start(timer,channel) HAL_OK
#define HAL_TIMEx_PWMN_Start(timer,channel) HAL_OK
static uint32_t HAL_GetTick(void){return tick;}
static void ADC_ResetCurrentProcessing_sp(void){}
void SSI_RearmValidation_sp(void){sample.valid=0;}
void ssi_process_sp(void){}
EncoderSample SSI_Snapshot(void){return sample;}
uint32_t SSI_GetValidSampleCount_sp(void){return sample.sequence;}
uint8_t SSI_IsFrameFresh_sp(uint32_t max){return sample.valid && tick-sample.tick_ms<=max;}
void Experiment_Control_FastDisable(void){}
float Experiment_Control_Update(float a,float b,float iq){(void)a;(void)b;return iq;}
#include "../slave_g474/Lib/Src/FOC_Control.c"

static void enable(void){
    g_adc_current_sp[1]=0;
    g_adc_vbus_sp=48;
    Motor_Enable(LOCAL_AXIS);
    assert(FOC_GetPowerState(LOCAL_AXIS)==1);
    sample.sequence+=2; sample.tick_ms=tick; sample.valid=1;
    sample.cycles=counter.CYCCNT;
    sample.angle_deg=current_angle_fy=5;
    Control_Loop(LOCAL_AXIS);
    assert(FOC_GetPowerState(LOCAL_AXIS)==2);
}
static void check_trip(FOC_FaultCode code){
    assert(FOC_GetPowerState(LOCAL_AXIS)==0 && FOC_GetFaultCode(LOCAL_AXIS)==code);
    assert(last_trip.code==(uint32_t)code && stops>=6);
    Motor_Disable(LOCAL_AXIS);
    assert(FOC_GetFaultCode(LOCAL_AXIS)==code);
}
int main(void){
    Control_Loop_Init();
    tick=UINT32_MAX-2;
    enable();
    FOC_SetSpeedTarget(LOCAL_AXIS, 1.0f);
    FOC_SetSpeedTarget(LOCAL_AXIS, NAN);
    assert(FOC_GetSpeedTarget(LOCAL_AXIS)==1.0f);
    for(int i=0;i<50;++i){
        counter.CYCCNT+=8500;
        if(i%5==0){++sample.sequence;sample.cycles=counter.CYCCNT;}
        Control_Loop(LOCAL_AXIS);
    }
    assert(writes>=150 && iq_given_fy>0);
    tick+=5;
    FOC_Supervise();
    check_trip(FOC_FAULT_CONTROL_STALL);
    enable();
    g_adc_current_sp[1]=13;
    Control_Loop(LOCAL_AXIS);
    check_trip(FOC_FAULT_CURRENT);
    enable();
    g_adc_vbus_sp=61;
    Control_Loop(LOCAL_AXIS);
    check_trip(FOC_FAULT_VBUS);
    enable();
    tick+=6;
    Control_Loop(LOCAL_AXIS);
    check_trip(FOC_FAULT_ENCODER_RUNTIME_TIMEOUT);
    assert(!FOC_StartElectricalCalibration(LOCAL_AXIS,11));
    assert(FOC_StartElectricalCalibration(LOCAL_AXIS,1));
    tick+=10001;
    Control_Loop(LOCAL_AXIS);
    check_trip(FOC_FAULT_CAL_TIMEOUT);
    puts("PASS: pitch control, stall/wrap, current, voltage, encoder, calibration and fault latch");
}
