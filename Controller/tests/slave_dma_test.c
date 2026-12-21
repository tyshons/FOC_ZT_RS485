/* Drive the real slave scheduler and circular RX callback with deterministic
 * fake DMA counters. No peripheral registers or serial hardware are used. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#define __MAIN_H
#define __USART_H__
#define SLAVE_AXIS 1
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x) (void)(x)
#define __DMB()
#define HAL_OK 0
typedef struct { uint16_t remaining; } UART_HandleTypeDef;
static UART_HandleTypeDef huart3;
static uint32_t tick, transmissions, aborts, starts, stops;
static uint8_t power;
#define __HAL_DMA_GET_COUNTER(x) huart3.remaining
#define HAL_UARTEx_ReceiveToIdle_DMA(u,b,n) (++starts,huart3.remaining=(n),0)
#define HAL_UART_AbortReceive(u) 0
#define HAL_UART_AbortTransmit(u) (++aborts)
#define HAL_UART_Transmit_DMA(u,b,n) (++transmissions,0)
static uint32_t HAL_GetTick(void) {return tick;}
#include "../slave_g474/Lib/Src/slave_app.c"

float current_speed_fy, i_q_fy, i_d_fy, position_given_fy;
float current_speed_sp, i_q_sp, i_d_sp, position_given_sp;
void Tracking_Init(void){}
void Tracking_Task(void){}
void Tracking_Reset(void){}
void Tracking_InputUpdate(int16_t e, bool valid){(void)e;(void)valid;}
void SSI_InitClock(void){}
void SSI_Background(void){}
void ssi_process_sp(void){}
EncoderSample SSI_Snapshot(void){return (EncoderSample){.angle_deg=42.0f,.valid=1,.tick_ms=tick};}
uint32_t SSI_GetTransferStartErrorCount_sp(void){return 0;}
uint32_t SSI_GetRejectedSampleCount_sp(void){return 0;}
uint32_t SSI_GetSpiErrorCount_sp(void){return 0;}
float FOC_GetElectricalOffset(FOC_Axis a){(void)a;return 0;}
float FOC_GetElectricalCalibrationUd(FOC_Axis a){(void)a;return 0;}
uint8_t FOC_IsPositionTargetValid(FOC_Axis a){(void)a;return 1;}
uint8_t FOC_IsElectricalCalibrationActive(FOC_Axis a){(void)a;return 0;}
uint8_t FOC_GetPowerState(FOC_Axis a){(void)a;return power;}
FOC_FaultCode FOC_GetFaultCode(FOC_Axis a){(void)a;return FOC_FAULT_NONE;}
void Motor_Disable(FOC_Axis a){assert(a==LOCAL_AXIS);power=0;++stops;}
void SlaveLegacy_Handle(const uint8_t *f,uint8_t n,SlaveReport r){
    (void)n;(void)r;
    if(f[2]==TT_MODE_DISABLE)Motor_Disable(LOCAL_AXIS);
    else if(f[2]==TT_MODE_ENABLE)power=2;
}
static void inject(const RsPacket *pkt){
    uint8_t bytes[RS_CAPACITY+RS_OVERHEAD];
    const size_t n=Rs_Encode(bytes,pkt);
    for(size_t i=0;i<n;++i){
        dma_rx[DMA_RX_SIZE-huart3.remaining]=bytes[i];
        if(!--huart3.remaining)huart3.remaining=DMA_RX_SIZE;
        if(huart3.remaining % (DMA_RX_SIZE/2)==0)
            HAL_UARTEx_RxEventCallback(&huart3,DMA_RX_SIZE-huart3.remaining);
    }
    HAL_UARTEx_RxEventCallback(&huart3,DMA_RX_SIZE-huart3.remaining);
    HAL_UARTEx_RxEventCallback(&huart3,0); /* late duplicate TC/IDLE */
}
int main(void){
    tick=UINT32_MAX-40U;
    Slave_Init();
    RsPacket poll={.axis=1,.kind=RS_POLL,.size=RS_POLL_SIZE};
    poll.data[4]=RS_MASTER_READY;
    for(unsigned i=0;i<100;++i){
        poll.sequence=i;
        inject(&poll);
        Slave_Task();
        assert(tx_state==TX_TURNAROUND && transmissions==i);
        tick+=2;Slave_Task();
        assert(tx_state==TX_IN_FLIGHT && transmissions==i+1);
        assert(tx_length==56 && Protocol_GetU16(encoded+5)==i);
        tick+=5;HAL_UART_TxCpltCallback(&huart3);
        tick+=3;
    }
    assert(!slave_uart_errors && !slave_uart_tx_errors && starts==1);
    inject(&poll);Slave_Task();tick+=2;Slave_Task();
    tick+=30;Slave_Task();
    assert(tx_state==TX_IDLE && aborts==1 && slave_uart_tx_errors==1);
    RsPacket cmd={.axis=1,.kind=RS_LEGACY,.size=7,.data={0,0,TT_MODE_ENABLE,1}};
    Legacy_Finish(cmd.data,7);
    assert(link_state==LINK_NEEDS_STOP);
    inject(&cmd);Slave_Task();
    assert(!power && tx_state==TX_IDLE);
    cmd.data[2]=TT_MODE_DISABLE; Legacy_Finish(cmd.data,7);
    inject(&cmd);Slave_Task();tick+=2;Slave_Task();tick+=5;HAL_UART_TxCpltCallback(&huart3);
    assert(link_state==LINK_ACTIVE);
    stops=0;
    cmd.data[2]=TT_MODE_ENABLE; Legacy_Finish(cmd.data,7);
    inject(&cmd);tick+=40;Slave_Task();
    assert(!power && slave_stale_requests==1);
    inject(&cmd);Slave_Task();
    assert(power==2);
    cmd.data[2]=TT_MODE_DISABLE;Legacy_Finish(cmd.data,7);
    inject(&cmd);Slave_Task();
    assert(!power && stops==1);
    HAL_UART_ErrorCallback(&huart3);Slave_Task();
    assert(starts==2 && slave_rx_restarts==1);
    tick+=501;Slave_Task();
    assert(link_state==LINK_LOST && !power);
    puts("PASS: circular DMA, duplicate events, wrap, stale writes, stop, TX timeout, recovery");
}
