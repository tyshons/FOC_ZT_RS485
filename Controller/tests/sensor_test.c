/* Minimal HAL substitutes. Compile the production SSI callbacks and modulator. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "FOC_Control.h"
#define SLAVE_APP_H
#define __SPI_H__
#define LOCAL_AXIS FOC_AXIS_FY
#define SPI1 1
#define HAL_SPI_STATE_READY 1
#define HAL_DMA_STATE_READY 1
#define HAL_OK 0
#define __get_PRIMASK() 0
#define __disable_irq()
#define __enable_irq()
#define HAL_SPI_GetState(x) 1
#define HAL_SPI_TransmitReceive_DMA(...) 0
#define HAL_SPI_Abort(x) 0
#define SystemCoreClock 170000000U
#define DWT_CTRL_CYCCNTENA_Msk 1
#define CoreDebug_DEMCR_TRCENA_Msk 1
static struct { uint32_t CTRL, CYCCNT, DEMCR; } counter;
#define DWT (&counter)
#define CoreDebug (&counter)
typedef struct {int State;} DMA;
typedef struct {int Instance; DMA *hdmatx, *hdmarx;} SPI_HandleTypeDef;
static DMA tx={1},rx={1};
static SPI_HandleTypeDef hspi1={1,&tx,&rx};
float current_angle_fy,current_angle_sp;
static uint32_t now=10;
uint32_t HAL_GetTick(void){return now;}
uint8_t FOC_GetPowerState(FOC_Axis axis){(void)axis; return 2;}
#include "../slave_g474/Lib/Src/ssi.c"
#include "FOC_Math.h"

static void push(float deg){
    SSI_State *p = &ssi_state_sp;
    uint32_t raw = ((uint32_t)(deg*524288/360)) << 4;
    counter.CYCCNT += 42500;
    ssi_process_sp();
    assert(p->in_flight);
    p->rx_buf[0]=raw>>16; p->rx_buf[1]=raw>>8; p->rx_buf[2]=raw;
    SSI_Background();
    HAL_SPI_TxRxCpltCallback(&hspi1);
}
int main(void){
    SSI_InitClock();
    push(10); push(10);
    assert(current_angle_fy>9.99f);
    push(0);
    assert(current_angle_fy>9.99f && SSI_GetRejectedSampleCount_sp()==1);
    const EncoderSample sample = SSI_Snapshot();
    assert(sample.valid && sample.sequence == 1 && sample.angle_deg==current_angle_fy);
    SSI_RearmValidation_sp();
    assert(!SSI_Snapshot().valid);
    push(0);
    assert(current_angle_fy>9.99f && SSI_GetFrameAgeMs_sp()==UINT32_MAX);
    push(359.9f); push(0);
    assert(current_angle_fy==0 && SSI_GetFrameAgeMs_sp()==0);
    for (int i=0;i<20;++i){++now;push(0.1f);}
    assert(!ssi_abort_count);
    ssi_process_sp();
    now+=4; SSI_Background();
    assert(ssi_abort_count==1 && !ssi_state_sp.in_flight);
    uint32_t a,b,c;
    svpwm_generate(0.001f,0,48,&a,&b,&c);
    assert(a>=2124 && b<=2126 && c<=2126);
    for(int i=0;i<360;++i){
        float theta=i*0.017453293f;
        svpwm_generate(26.4f*cosf(theta),26.4f*sinf(theta),48,&a,&b,&c);
        assert(a<=4249 && b<=4249 && c<=4249);
    }
    puts("PASS: SSI publication, wrap, watchdog, SVPWM");
}
