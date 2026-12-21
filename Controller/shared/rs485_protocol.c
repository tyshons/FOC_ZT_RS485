#include "rs485_protocol.h"

#include <string.h>

volatile uint32_t rs_invalid_length, rs_invalid_crc, rs_partial_timeouts;

enum { RS_HEAD0 = 0xC3, RS_HEAD1 = 0x3C, RS_BYTE_GAP_MS = 8 };

uint16_t Protocol_Crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xFFFF;
    while (size-- > 0U) {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & 1U) != 0U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

uint16_t Protocol_GetU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

uint32_t Protocol_GetU32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

float Protocol_GetFloat(const uint8_t *data)
{
    const uint32_t bits = Protocol_GetU32(data);
    float value;
    _Static_assert(sizeof(value) == sizeof(bits), "Protocol uses float32");
    memcpy(&value, &bits, sizeof(value));
    return value;
}

void Protocol_PutU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

void Protocol_PutU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

void Protocol_PutFloat(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Protocol_PutU32(data, bits);
}

size_t Rs_Encode(uint8_t *bytes, const RsPacket *packet)
{
    if ((packet->size > RS_CAPACITY) || (packet->axis >= AXIS_COUNT)) {
        return 0;
    }
    bytes[0] = RS_HEAD0;
    bytes[1] = RS_HEAD1;
    bytes[2] = packet->size;
    bytes[3] = packet->axis;
    bytes[4] = packet->kind;
    Protocol_PutU16(bytes + 5, packet->sequence);
    memcpy(bytes + 7, packet->data, packet->size);
    Protocol_PutU16(bytes + 7 + packet->size, Protocol_Crc16(bytes + 2, 5U + packet->size));
    return RS_OVERHEAD + packet->size;
}

bool Rs_Parse(RsParser *parser, uint8_t byte, uint32_t now, RsPacket *packet)
{
    if ((uint32_t)(now - parser->last_byte_ms) >= RS_BYTE_GAP_MS) {
        if (parser->used) ++rs_partial_timeouts;
        parser->used = 0;
    }
    parser->last_byte_ms = now;
    if (parser->used == 0U) {
        if (byte == RS_HEAD0) {
            parser->bytes[parser->used++] = byte;
        }
        return false;
    }
    if ((parser->used == 1U) && (byte != RS_HEAD1)) {
        parser->used = (byte == RS_HEAD0) ? 1U : 0U;
        return false;
    }
    parser->bytes[parser->used++] = byte;
    if (parser->used < 3U) {
        return false;
    }
    const uint8_t size = parser->bytes[2];
    if (size > RS_CAPACITY) {
        ++rs_invalid_length;
        parser->used = 0;
        return false;
    }
    if (parser->used < RS_OVERHEAD + size) {
        return false;
    }
    parser->used = 0;
    if ((parser->bytes[3] >= AXIS_COUNT) ||
        (Protocol_GetU16(parser->bytes + 7 + size) != Protocol_Crc16(parser->bytes + 2, 5U + size))) {
        ++rs_invalid_crc;
        return false;
    }
    packet->size = size;
    packet->axis = parser->bytes[3];
    packet->kind = parser->bytes[4];
    packet->sequence = Protocol_GetU16(parser->bytes + 5);
    memcpy(packet->data, parser->bytes + 7, size);
    return true;
}

void Rs_WriteSnapshot(uint8_t *data, const AxisSnapshot *s)
{
    Protocol_PutFloat(data, s->angle);
    Protocol_PutFloat(data + 4, s->speed_deg_s);
    Protocol_PutFloat(data + 8, s->iq);
    Protocol_PutFloat(data + 12, s->id);
    Protocol_PutFloat(data + 16, s->position_target);
    Protocol_PutFloat(data + 20, s->offset);
    Protocol_PutFloat(data + 24, s->calibration_id);
    Protocol_PutU32(data + 28, s->ssi_age);
    Protocol_PutU32(data + 32, s->ssi_start_errors);
    Protocol_PutU32(data + 36, s->ssi_rejected);
    Protocol_PutU32(data + 40, s->ssi_errors);
    data[44] = s->flags;
    data[45] = s->power;
    data[46] = s->fault;
}

void Rs_ReadSnapshot(AxisSnapshot *s, const uint8_t *data)
{
    s->angle = Protocol_GetFloat(data);
    s->speed_deg_s = Protocol_GetFloat(data + 4);
    s->iq = Protocol_GetFloat(data + 8);
    s->id = Protocol_GetFloat(data + 12);
    s->position_target = Protocol_GetFloat(data + 16);
    s->offset = Protocol_GetFloat(data + 20);
    s->calibration_id = Protocol_GetFloat(data + 24);
    s->ssi_age = Protocol_GetU32(data + 28);
    s->ssi_start_errors = Protocol_GetU32(data + 32);
    s->ssi_rejected = Protocol_GetU32(data + 36);
    s->ssi_errors = Protocol_GetU32(data + 40);
    s->flags = data[44];
    s->power = data[45];
    s->fault = data[46];
}
