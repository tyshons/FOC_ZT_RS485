#include "master_app.h"
#include "usart.h"

#include <string.h>

enum { RX_CAPACITY = 256, TX_CAPACITY = 1024 };

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t buffer[RX_CAPACITY];
    uint8_t input;
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t errors;
    volatile bool restart;
} UartReceive;

static UartReceive ports[PORT_COUNT] = {
    [PORT_HOST] = {.uart = &huart1},
    [PORT_TRACK] = {.uart = &huart2},
    [PORT_BUS] = {.uart = &huart3},
};

static uint8_t host_output[TX_CAPACITY];
static uint16_t tx_head;
static volatile uint16_t tx_tail;
static volatile uint16_t tx_size;
static uint32_t bus_tx_started, host_tx_started;
volatile uint32_t bus_tx_recoveries, host_tx_recoveries;
static uint8_t bus_tx_copy[64];

static void arm_rx(UartReceive *rx)
{
    if (HAL_UART_Receive_IT(rx->uart, &rx->input, 1U) != HAL_OK) {
        rx->restart = true;
    }
}

uint32_t MasterIo_Now(void)
{
    return HAL_GetTick();
}

void MasterIo_Init(void)
{
    for (uint8_t i = 0; i < PORT_COUNT; ++i) {
        arm_rx(&ports[i]);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    for (uint8_t i = 0; i < PORT_COUNT; ++i) {
        UartReceive *rx = &ports[i];
        if (rx->uart == uart) {
            const uint16_t next = (rx->head + 1U) % RX_CAPACITY;
            if (next == rx->tail) {
                ++rx->errors;
            } else {
                rx->buffer[rx->head] = rx->input;
                __DMB();
                rx->head = next;
            }
            arm_rx(rx);
            return;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1 && tx_size != 0U && uart->gState == HAL_UART_STATE_READY) {
        tx_size = 0;
    }
    for (uint8_t i = 0; i < PORT_COUNT; ++i) {
        UartReceive *rx = &ports[i];
        if (rx->uart == uart) {
            ++rx->errors;
            /* A non-blocking line error may leave HAL reception armed. */
            if (uart->RxState == HAL_UART_STATE_READY) {
                arm_rx(rx);
            }
            return;
        }
    }
}

bool MasterIo_GetByte(uint8_t port, uint8_t *byte)
{
    UartReceive *rx = &ports[port];
    if (rx->tail == rx->head) {
        return false;
    }
    __DMB();
    *byte = rx->buffer[rx->tail];
    __DMB();
    rx->tail = (rx->tail + 1U) % RX_CAPACITY;
    return true;
}

uint32_t MasterIo_RxErrors(uint8_t port)
{
    return ports[port].errors;
}

bool MasterIo_SendHost(const uint8_t *data, uint16_t size)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint16_t tail = tx_tail;
    const uint16_t head = tx_head;
    __set_PRIMASK(irq_state);

    const uint16_t free_bytes = (tail + TX_CAPACITY - head - 1U) % TX_CAPACITY;
    if (size > free_bytes) {
        return false;
    }
    uint16_t first = TX_CAPACITY - head;
    if (first > size) {
        first = size;
    }
    memcpy(host_output + head, data, first);
    memcpy(host_output, data + first, size - first);
    __disable_irq();
    tx_head = (head + size) % TX_CAPACITY;
    __set_PRIMASK(irq_state);
    return true;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1) {
        tx_tail = (tx_tail + tx_size) % TX_CAPACITY;
        tx_size = 0;
    }
}

bool MasterIo_SendBus(uint8_t *data, uint16_t size)
{
    /* The caller can re-encode a new request after a timeout even if the
     * previous ISR never saw TC. Keep the in-flight bytes private. */
    if (huart3.gState != HAL_UART_STATE_READY || !size || size > sizeof(bus_tx_copy)) return false;
    memcpy(bus_tx_copy, data, size);
    bus_tx_started = HAL_GetTick();
    return HAL_UART_Transmit_IT(&huart3, bus_tx_copy, size) == HAL_OK;
}

void MasterIo_Service(void)
{
    const uint32_t now = HAL_GetTick();
    if (huart3.gState == HAL_UART_STATE_BUSY_TX && now - bus_tx_started > 15U) {
        ++bus_tx_recoveries;
        (void)HAL_UART_AbortTransmit(&huart3);
    }
    if (huart1.gState == HAL_UART_STATE_BUSY_TX && now - host_tx_started > 150U) {
        ++host_tx_recoveries;
        (void)HAL_UART_AbortTransmit(&huart1);
    }
    for (uint8_t i = 0; i < PORT_COUNT; ++i) {
        UartReceive *rx = &ports[i];
        if (rx->restart) {
            const uint32_t irq_state = __get_PRIMASK();
            __disable_irq();
            rx->restart = false;
            (void)HAL_UART_AbortReceive(rx->uart);
            arm_rx(rx);
            __set_PRIMASK(irq_state);
        }
    }
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (tx_size != 0U && huart1.gState == HAL_UART_STATE_READY) {
        tx_size = 0;
    }
    if (tx_size == 0U && tx_head != tx_tail) {
        const uint16_t start = tx_tail;
        const uint16_t len = (tx_head > start) ? (tx_head - start) : (TX_CAPACITY - start);
        tx_size = len;
        host_tx_started = now;
        if (HAL_UART_Transmit_IT(&huart1, host_output + start, len) != HAL_OK) {
            tx_size = 0;
        }
    }
    __set_PRIMASK(irq_state);
}
