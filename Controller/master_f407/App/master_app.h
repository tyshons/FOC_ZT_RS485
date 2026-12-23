#ifndef MASTER_APP_H
#define MASTER_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { PORT_HOST, PORT_TRACK, PORT_BUS, PORT_COUNT };

/* Read-only observation via SWD. Counts wrap modulo 2^32. */
typedef struct {
    uint32_t bytes, valid_frames, invalid_frames, rx_errors;
    uint32_t last_byte_ms, last_valid_ms;
    int16_t x, y;
} TrackingDiagnostics;
extern volatile TrackingDiagnostics tracking_diag;

void Master_Init(void);
void Master_Task(void);

uint32_t MasterIo_Now(void);
void MasterIo_Init(void);
void MasterIo_Service(void);
bool MasterIo_GetByte(uint8_t port, uint8_t *byte);
uint32_t MasterIo_RxErrors(uint8_t port);
bool MasterIo_SendHost(const uint8_t *data, uint16_t size);
bool MasterIo_SendBus(uint8_t *data, uint16_t size);

#endif
