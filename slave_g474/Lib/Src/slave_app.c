#include "slave_app.h"

#include "legacy_protocol.h"
#include "rs485_protocol.h"
#include "ssi.h"
#include "tracking.h"
#include "usart.h"

#include <string.h>

enum { DMA_RX_SIZE = 64, RX_SIZE = 256, SSI_IDLE_PERIOD_MS = 2 };

static uint8_t dma_rx[DMA_RX_SIZE];
static uint8_t rx[RX_SIZE];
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
static bool linked;
static bool tripped;
volatile uint32_t slave_uart_errors;
volatile uint32_t slave_uart_tx_errors;

static void start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_rx, sizeof(dma_rx)) != HAL_OK) {
        rx_start_failed = true;
        return;
    }
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t count)
{
    if (uart != &huart3) {
        return;
    }
    for (uint16_t i = 0; i < count; ++i) {
        const uint16_t next = (rx_head + 1U) % RX_SIZE;
        if (next == rx_tail) {
            rx_reset = true;
            ++slave_uart_errors;
            break;
        }
        rx[rx_head] = dma_rx[i];
        rx_head = next;
    }
    start_rx();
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
    AxisSnapshot snapshot = {
        .angle = pitch ? current_angle_fy : current_angle_sp,
        .speed_deg_s = 6.0f * (pitch ? current_speed_fy : current_speed_sp),
        .iq = pitch ? i_q_fy : i_q_sp,
        .id = pitch ? i_d_fy : i_d_sp,
        .position_target = pitch ? position_given_fy : position_given_sp,
        .offset = FOC_GetElectricalOffset(LOCAL_AXIS),
        .calibration_id = FOC_GetElectricalCalibrationUd(LOCAL_AXIS),
        .ssi_age = SSI_GetFrameAgeMs_sp(),
        .ssi_start_errors = SSI_GetTransferStartErrorCount_sp(),
        .ssi_rejected = SSI_GetRejectedSampleCount_sp(),
        .ssi_errors = SSI_GetSpiErrorCount_sp(),
        .flags = (FOC_IsPositionTargetValid(LOCAL_AXIS) ? RS_TARGET_VALID : 0) |
                 (FOC_IsElectricalCalibrationActive(LOCAL_AXIS) ? RS_CAL_ACTIVE : 0),
        .power = FOC_GetPowerState(LOCAL_AXIS),
        .fault = FOC_GetFaultCode(LOCAL_AXIS),
    };
    __set_PRIMASK(irq_state);
    if (tripped && (snapshot.fault == FOC_FAULT_NONE)) {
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
    response.size = RS_SNAPSHOT_SIZE;
    const uint32_t request_time = now;
    uint32_t response_limit = RS_NORMAL_RESPONSE_MS;
    if ((request.kind == RS_POLL) && (request.size == RS_POLL_SIZE)) {
        if ((request.data[4] & RS_MASTER_READY) == 0U) {
            if (FOC_GetPowerState(LOCAL_AXIS) != 0U) {
                Motor_Disable(LOCAL_AXIS);
            }
            Tracking_Reset();
            tracking_sequence_valid = false;
        } else {
            poll_tracking(request.data);
        }
        linked = true;
        last_contact_ms = now;
    } else if ((request.kind == RS_LEGACY) && linked &&
               (request.size <= TT_MAX_COMMAND) && Legacy_Valid(request.data, request.size)) {
        last_contact_ms = now;
        const uint8_t mode = request.data[2];
        if ((request.size == 7U) && (mode == TT_MODE_DISABLE) &&
            (request.data[3] == SLAVE_AXIS)) {
            Tracking_Reset();
        }
        const bool enables = (request.size == 7U) && (mode == TT_MODE_ENABLE) &&
                             (request.data[3] == SLAVE_AXIS);
        if (enables) {
            tripped = false;
        }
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

    uint8_t encoded[RS_CAPACITY + RS_OVERHEAD];
    const uint16_t size = (uint16_t)Rs_Encode(encoded, &response);
    const uint32_t transmit_ms = ((uint32_t)size * 10000U + RS_BAUD - 1U) / RS_BAUD;
    /* Leave time for the main board's automatic RS-485 driver to release A/B. */
    HAL_Delay(1U);
    const uint32_t elapsed = HAL_GetTick() - request_time;
    /* Never transmit after the master's reply window, while giving enough
     * polling headroom under 20 kHz ADC + SPI DMA preemption. */
    if ((elapsed + transmit_ms + RS_TURNAROUND_MS) < response_limit) {
        const uint32_t window_left = response_limit - elapsed - RS_TURNAROUND_MS;
        uint32_t tx_timeout = transmit_ms + 8U;
        if (tx_timeout > window_left) {
            tx_timeout = window_left;
        }
        if (HAL_UART_Transmit(&huart3, encoded, size, tx_timeout) != HAL_OK) {
            ++slave_uart_tx_errors;
            if (huart3.gState != HAL_UART_STATE_READY) {
                (void)HAL_UART_AbortTransmit(&huart3);
            }
        }
    }
}

void Slave_Init(void)
{
    Tracking_Init();
    start_rx();
}

void Slave_Task(void)
{
    const uint32_t now = HAL_GetTick();
    if (linked && (uint32_t)(now - last_contact_ms) >= RS_NODE_TIMEOUT_MS) {
        linked = false;
        tripped = true;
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
        rx_start_failed = false;
        (void)HAL_UART_AbortReceive(&huart3);
        start_rx();
    }

    for (uint16_t count = 0; count < RX_SIZE && rx_tail != rx_head; ++count) {
        const uint8_t byte = rx[rx_tail];
        rx_tail = (rx_tail + 1U) % RX_SIZE;
        if (Rs_Parse(&parser, byte, HAL_GetTick(), &request)) {
            handle_request(HAL_GetTick());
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
