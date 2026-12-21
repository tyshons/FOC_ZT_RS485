#ifndef RS485_PROTOCOL_H
#define RS485_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    AXIS_SP = 0,
    AXIS_FY = 1,
    AXIS_COUNT = 2,
    RS_POLL = 1,
    RS_LEGACY = 2,
    RS_RESPONSE = 0x80,
    RS_CAPACITY = 144,
    RS_OVERHEAD = 9,
    RS_BAUD = 115200,
    RS_NODE_TIMEOUT_MS = 500,
    RS_NORMAL_RESPONSE_MS = 30,
    RS_CAL_RESPONSE_MS = 180,
    RS_TURNAROUND_MS = 2,
    RS_POLL_SIZE = 5,
    RS_TRACK_VALID = 1,
    RS_MASTER_READY = 2,
    RS_SNAPSHOT_SIZE = 47,
    RS_TARGET_VALID = 1,
    RS_CAL_ACTIVE = 2,
    RS_LINK_FAULT = 4
};

typedef struct {
    uint8_t axis;
    uint8_t kind;
    uint16_t sequence;
    uint8_t size;
    uint8_t data[RS_CAPACITY];
} RsPacket;

typedef struct {
    uint8_t bytes[RS_CAPACITY + RS_OVERHEAD];
    uint16_t used;
    uint32_t last_byte_ms;
} RsParser;

typedef struct {
    float angle;
    float speed_deg_s;
    float iq;
    float id;
    float position_target;
    float offset;
    float calibration_id;
    uint32_t ssi_age;
    uint32_t ssi_start_errors;
    uint32_t ssi_rejected;
    uint32_t ssi_errors;
    uint8_t flags;
    uint8_t power;
    uint8_t fault;
} AxisSnapshot;

uint16_t Protocol_Crc16(const uint8_t *data, size_t size);
uint16_t Protocol_GetU16(const uint8_t *data);
uint32_t Protocol_GetU32(const uint8_t *data);
float Protocol_GetFloat(const uint8_t *data);
void Protocol_PutU16(uint8_t *data, uint16_t value);
void Protocol_PutU32(uint8_t *data, uint32_t value);
void Protocol_PutFloat(uint8_t *data, float value);
size_t Rs_Encode(uint8_t *bytes, const RsPacket *packet);
bool Rs_Parse(RsParser *parser, uint8_t byte, uint32_t now, RsPacket *packet);
void Rs_WriteSnapshot(uint8_t *bytes, const AxisSnapshot *snapshot);
void Rs_ReadSnapshot(AxisSnapshot *snapshot, const uint8_t *bytes);

#endif
