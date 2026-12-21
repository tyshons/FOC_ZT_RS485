#include "slave_app.h"

#include "legacy_protocol.h"
#include "rs485_protocol.h"
#include "ssi.h"
#include "tracking.h"
#include "usart.h"

#include <string.h>

enum { DMA_RX_SIZE = 256, RX_SIZE = 512, SSI_IDLE_PERIOD_MS = 2 };

static uint8_t dma_rx[DMA_RX_SIZE];
static uint8_t rx[RX_SIZE];
static uint32_t rx_tick[RX_SIZE];
static uint16_t dma_cursor;
volatile uint32_t slave_rx_peak, slave_stale_requests, slave_rx_restarts;
typedef enum { TX_IDLE, TX_TURNAROUND, TX_IN_FLIGHT } TxState;
static volatile TxState tx_state;
static uint8_t encoded[RS_CAPACITY + RS_OVERHEAD];
static uint16_t tx_length;
static uint32_t tx_request_ms, tx_budget, tx_wire_ms;
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_reset;
static volatile bool rx_start_failed;

static RsParser parser;
static RsPacket request;
static RsPacket response;
static uint32_t last_contact_ms;
static uint32_t last_idle_ssi_ms;
static uint16_t last_tracking_sequence;
static bool tracking_sequence_valid;
typedef enum { LINK_WAIT_POLL, LINK_NEEDS_STOP, LINK_ACTIVE, LINK_LOST } LinkState;
static LinkState link_state;
volatile uint32_t slave_uart_errors;
volatile uint32_t slave_uart_tx_errors;

static void start_rx(void)
{
    dma_cursor = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_rx, sizeof(dma_rx)) != HAL_OK) {
        rx_start_failed = true;
        return;
    }
    /* Keep HT and TC active, including when there is no IDLE edge. */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t count)
{
    (void)count;
    if (uart != &huart3 || rx_start_failed) return;
    /* HT, TC and IDLE can be pending together. A live producer position
     * deduplicates coincident events and does not rewind on a late IRQ. */
    const uint16_t end = (DMA_RX_SIZE - __HAL_DMA_GET_COUNTER(uart->hdmarx)) % DMA_RX_SIZE;
    const uint32_t tick = HAL_GetTick();
    uint16_t head = rx_head;
    while (dma_cursor != end) {
        const uint16_t next = (head + 1U) % RX_SIZE;
        if (next == rx_tail) {
            ++slave_uart_errors;
            rx_reset = true;
            dma_cursor = end;
            return;
        }
        rx_tick[head] = tick;
        rx[head] = dma_rx[dma_cursor];
        dma_cursor = (dma_cursor + 1U) % DMA_RX_SIZE;
        head = next;
    }
    const uint16_t pending = (head + RX_SIZE - rx_tail) % RX_SIZE;
    if (pending > slave_rx_peak) slave_rx_peak = pending;
    __DMB();
    rx_head = head;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) tx_state = TX_IDLE;
}

static void service_tx(void)
{
    const uint32_t age = HAL_GetTick() - tx_request_ms;
    if (tx_state == TX_TURNAROUND) {
        if (age + tx_wire_ms + RS_TURNAROUND_MS >= tx_budget) {
            ++slave_uart_tx_errors;
            tx_state = TX_IDLE;
        } else if (age >= 2U) {
            tx_state = TX_IN_FLIGHT;
            if (HAL_UART_Transmit_DMA(&huart3, encoded, tx_length) != HAL_OK) {
                ++slave_uart_tx_errors;
                tx_state = TX_IDLE;
            }
        }
    } else if (tx_state == TX_IN_FLIGHT && age >= tx_budget - RS_TURNAROUND_MS) {
        ++slave_uart_tx_errors;
        (void)HAL_UART_AbortTransmit(&huart3);
        tx_state = TX_IDLE;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) {
        ++slave_uart_errors;
        rx_reset = true;
        rx_start_failed = true;
    }
}

static void capture_reply(const uint8_t *bytes, uint8_t size)
{
    if ((uint16_t)response.size + size <= RS_CAPACITY) {
        memcpy(response.data + response.size, bytes, size);
        response.size += size;
    }
}

static AxisSnapshot sample_axis(void)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const bool pitch = LOCAL_AXIS == FOC_AXIS_FY;
    const EncoderSample sample = SSI_Snapshot();
    AxisSnapshot snapshot = {
        .angle = sample.angle_deg,
        .speed_deg_s = 6.0f * (pitch ? current_speed_fy : current_speed_sp),
        .iq = pitch ? i_q_fy : i_q_sp,
        .id = pitch ? i_d_fy : i_d_sp,
        .position_target = pitch ? position_given_fy : position_given_sp,
        .offset = FOC_GetElectricalOffset(LOCAL_AXIS),
        .calibration_id = FOC_GetElectricalCalibrationUd(LOCAL_AXIS),
        .ssi_age = sample.valid ? HAL_GetTick() - sample.tick_ms : UINT32_MAX,
        .ssi_start_errors = SSI_GetTransferStartErrorCount_sp(),
        .ssi_rejected = SSI_GetRejectedSampleCount_sp(),
        .ssi_errors = SSI_GetSpiErrorCount_sp(),
        .flags = (FOC_IsPositionTargetValid(LOCAL_AXIS) ? RS_TARGET_VALID : 0) |
                 (FOC_IsElectricalCalibrationActive(LOCAL_AXIS) ? RS_CAL_ACTIVE : 0),
        .power = FOC_GetPowerState(LOCAL_AXIS),
        .fault = FOC_GetFaultCode(LOCAL_AXIS),
    };
    __set_PRIMASK(irq_state);
    if (link_state == LINK_NEEDS_STOP && (snapshot.fault == FOC_FAULT_NONE)) {
        snapshot.fault = RS_LINK_FAULT;
    }
    return snapshot;
}

static void poll_tracking(const uint8_t *data)
{
    const uint16_t sequence = Protocol_GetU16(data);
    const bool valid = (data[4] & RS_TRACK_VALID) != 0U;
    if (!valid || !tracking_sequence_valid || (sequence != last_tracking_sequence)) {
        last_tracking_sequence = sequence;
        tracking_sequence_valid = valid;
        Tracking_InputUpdate((int16_t)Protocol_GetU16(data + 2), valid);
    }
}

static void handle_request(uint32_t now)
{
    if (request.axis != SLAVE_AXIS) {
        return;
    }
    const bool disable = request.kind == RS_LEGACY && request.size == 7U &&
                         request.data[2] == TT_MODE_DISABLE &&
                         request.data[3] == SLAVE_AXIS && Legacy_Valid(request.data, 7);
    if (tx_state != TX_IDLE || HAL_GetTick() - now >= RS_NORMAL_RESPONSE_MS) {
        /* Do not execute delayed writes, refresh the lease or reply out of slot.
         * A correctly addressed stop must still take effect. */
        ++slave_stale_requests;
        if (disable) {
            if (tx_state == TX_TURNAROUND) tx_state = TX_IDLE;
            Tracking_Reset();
            Motor_Disable(LOCAL_AXIS);
        }
        return;
    }
    response.size = RS_SNAPSHOT_SIZE;
    const uint32_t request_time = now;
    uint32_t response_limit = RS_NORMAL_RESPONSE_MS;
    if ((request.kind == RS_POLL) && (request.size == RS_POLL_SIZE)) {
        if (link_state != LINK_ACTIVE || !(request.data[4] & RS_MASTER_READY)) {
            link_state = LINK_NEEDS_STOP;
            if (FOC_GetPowerState(LOCAL_AXIS) != 0U) {
                Motor_Disable(LOCAL_AXIS);
            }
            Tracking_Reset();
            tracking_sequence_valid = false;
        } else {
            poll_tracking(request.data);
        }
        last_contact_ms = now;
    } else if ((request.kind == RS_LEGACY) &&
               (link_state == LINK_ACTIVE || (link_state == LINK_NEEDS_STOP && disable)) &&
               (request.size <= TT_MAX_COMMAND) && Legacy_Valid(request.data, request.size)) {
        last_contact_ms = now;
        const uint8_t mode = request.data[2];
        if ((request.size == 7U) && (mode == TT_MODE_DISABLE) &&
            (request.data[3] == SLAVE_AXIS)) {
            Tracking_Reset();
        }
        if (disable) link_state = LINK_ACTIVE;
        if ((mode == TT_MODE_EXT) && (request.data[3] == TT_EXT_ADC_DIAGNOSTIC_REPORT) &&
            (request.size == 9U)) {
            response_limit = RS_CAL_RESPONSE_MS;
        }
        SlaveLegacy_Handle(request.data, request.size, capture_reply);
    } else {
        return;
    }
    const AxisSnapshot snapshot = sample_axis();
    Rs_WriteSnapshot(response.data, &snapshot);
    response.axis = SLAVE_AXIS;
    response.sequence = request.sequence;
    response.kind = request.kind | RS_RESPONSE;

    tx_length = (uint16_t)Rs_Encode(encoded, &response);
    tx_wire_ms = ((uint32_t)tx_length * 10000U + RS_BAUD - 1U) / RS_BAUD;
    tx_request_ms = request_time;
    tx_budget = response_limit;
    tx_state = TX_TURNAROUND;
}

void Slave_Init(void)
{
    SSI_InitClock();
    Tracking_Init();
    start_rx();
}

void Slave_Task(void)
{
    const uint32_t now = HAL_GetTick();
    service_tx();
    if ((link_state == LINK_ACTIVE || link_state == LINK_NEEDS_STOP) &&
        now - last_contact_ms >= RS_NODE_TIMEOUT_MS) {
        link_state = LINK_LOST;
        tracking_sequence_valid = false;
        Tracking_Reset();
        Motor_Disable(LOCAL_AXIS);
    }
    if (rx_reset) {
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        rx_reset = false;
        rx_tail = rx_head;
        parser.used = 0;
        __set_PRIMASK(irq_state);
    }
    if (rx_start_failed) {
        ++slave_rx_restarts;
        if (HAL_UART_AbortReceive(&huart3) == HAL_OK) {
            rx_start_failed = false;
            start_rx();
        }
        return;
    }

    for (uint16_t count = 0; count < RX_SIZE && rx_tail != rx_head; ++count) {
        __DMB();
        const uint32_t received = rx_tick[rx_tail];
        const uint8_t byte = rx[rx_tail];
        __DMB();
        rx_tail = (rx_tail + 1U) % RX_SIZE;
        if (Rs_Parse(&parser, byte, received, &request)) {
            handle_request(received);
        }
    }
    SSI_Background();
    if (!FOC_GetPowerState(LOCAL_AXIS) &&
        (uint32_t)(now - last_idle_ssi_ms) >= SSI_IDLE_PERIOD_MS) {
        last_idle_ssi_ms = now;
        ssi_process_sp();
    }
    Tracking_Task();
}
