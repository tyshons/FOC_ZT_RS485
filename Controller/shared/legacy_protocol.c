#include "legacy_protocol.h"

#include "rs485_protocol.h"
#include <string.h>

enum { LEGACY_IDLE_MS = 3 };

static uint8_t checksum(const uint8_t *frame, uint8_t size)
{
    uint8_t sum = 0;
    for (uint8_t i = 2; i < size; ++i) {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum;
}

bool Legacy_Valid(const uint8_t *frame, uint8_t size)
{
    return (size >= 7U) && (frame[0] == TT_HEAD0) && (frame[1] == TT_HEAD1) &&
           (frame[size - 2U] == TT_TAIL0) && (frame[size - 1U] == TT_TAIL1) &&
           (frame[size - 3U] == checksum(frame, size - 3U));
}

void Legacy_Finish(uint8_t *frame, uint8_t size)
{
    frame[0] = TT_HEAD0;
    frame[1] = TT_HEAD1;
    frame[size - 3U] = checksum(frame, size - 3U);
    frame[size - 2U] = TT_TAIL0;
    frame[size - 1U] = TT_TAIL1;
}

uint8_t Legacy_ReportSize(uint8_t function)
{
    switch (function) {
        case TT_EXT_PID_REPORT: return 22;
        case TT_EXT_TELEMETRY_REPORT: return 33;
        case TT_EXT_TARGET_REPORT: return 16;
        case TT_EXT_EXPERIMENT_REPORT: return 33;
        case TT_EXT_SPEED_REPORT: return 23;
        case TT_EXT_HEALTH_REPORT: return 57;
        case TT_EXT_ADC_DIAGNOSTIC_REPORT: return 21;
        case TT_EXT_SWEEP_RESULT_REPORT: return 37;
        case TT_EXT_ESO_REPORT: return 67;
        case TT_EXT_LFF_REPORT: return 80;
        case TT_EXT_LFF_ORDER_REPORT: return 35;
        case TT_EXT_LFF_TABLE_REPORT: return 79;
        case TT_EXT_ELECTRICAL_CALIBRATION_REPORT: return 37;
        case TT_EXT_CONFIG: return 23;
        default: return 0;
    }
}

/* Length is inferred from the opcode. Multiple historical lengths are accepted. */
static uint32_t command_lengths(uint8_t mode, uint8_t function)
{
    if ((mode == TT_MODE_ENABLE) || (mode == TT_MODE_DISABLE)) {
        return 1UL << 7;
    }
    if (mode == TT_MODE_SERVO) {
        switch (function) {
            case TT_FUNC_PID: return 1UL << 21;
            case TT_FUNC_ANGLE: return (1UL << 12) | (1UL << 15);
            case TT_FUNC_SPEED: return 1UL << 12;
            case 3: case 4: case 5: return 1UL << 8;
            default: return 0;
        }
    }
    if (mode == TT_MODE_TRACK) {
        return (function == TT_TRACK_FUNC_PID) ? (1UL << 21) :
               ((function <= TT_TRACK_FUNC_ENABLE) ? (1UL << 8) : 0U);
    }
    if (mode != TT_MODE_EXT) {
        return 0;
    }
    switch (function) {
        case TT_EXT_PID_QUERY: return 1UL << 10;
        case TT_EXT_TARGET_QUERY: case TT_EXT_LFF_REPORT: return 1UL << 7;
        case TT_EXT_EXPERIMENT_CONFIG: return (1UL << 7) | (1UL << 16) | (1UL << 20);
        case TT_EXT_ADC_DIAGNOSTIC_REPORT: return (1UL << 7) | (1UL << 8) | (1UL << 9);
        case TT_EXT_SWEEP_RESULT_REPORT: case TT_EXT_LFF_ORDER_REPORT: return 1UL << 8;
        case TT_EXT_LFF_TABLE_REPORT: return 1UL << 9;
        case TT_EXT_ESO_CONFIG: return (1UL << 7) | (1UL << 20);
        case TT_EXT_ELECTRICAL_CALIBRATION: return (1UL << 7) | (1UL << 13);
        case TT_EXT_CONFIG: return (1UL << 8) | (1UL << 9) | (1UL << 17);
        default: return 0;
    }
}

static LegacyParseResult finish_command(LegacyParser *parser, LegacyCommand *command)
{
    if ((parser->size >= 7U) &&
        ((command_lengths(parser->data[2], parser->data[3]) & (1UL << parser->size)) != 0U) &&
        Legacy_Valid(parser->data, parser->size)) {
        command->size = parser->size;
        memcpy(command->data, parser->data, parser->size);
        parser->size = 0;
        return TT_PARSE_COMMAND;
    }
    /* A truncated command may have consumed the start of the next frame.
     * Only look inside a candidate after the outer frame failed validation. */
    for (uint8_t i = 1; i < parser->size; ++i) {
        const uint8_t n = parser->size - i;
        const uint8_t *suffix = parser->data + i;
        if (suffix[0] != TT_HEAD0 || (n >= 2 && suffix[1] != TT_HEAD1)) continue;
        if (n >= 4) {
            const uint32_t lens = command_lengths(suffix[2], suffix[3]);
            if ((lens & (1UL << 7)) && n >= 7 && suffix[2] == TT_MODE_DISABLE &&
                Legacy_Valid(suffix, 7)) {
                command->size = 7;
                memcpy(command->data, suffix, 7);
                parser->size = 0;
                return TT_PARSE_COMMAND;
            }
            if ((lens & (1UL << n)) && Legacy_Valid(suffix, n)) {
                command->size = n;
                memcpy(command->data, suffix, n);
                parser->size = 0;
                return TT_PARSE_COMMAND;
            }
            if (!(lens >> (n + 1U))) continue;
        }
        memmove(parser->data, suffix, n);
        parser->size = n;
        return TT_PARSE_INVALID;
    }
    parser->size = 0;
    return TT_PARSE_INVALID;
}

static bool accept_header(LegacyParser *parser, uint8_t byte)
{
    if ((parser->size == 0U) || ((parser->size == 1U) && (byte != TT_HEAD1))) {
        parser->size = 0;
        if (byte == TT_HEAD0) {
            parser->data[parser->size++] = byte;
        }
        return false;
    }
    return true;
}

LegacyParseResult Legacy_ParseByte(LegacyParser *parser, uint8_t byte, uint32_t now, LegacyCommand *command)
{
    parser->last_byte_ms = now;
    if (!accept_header(parser, byte)) {
        return TT_PARSE_WAIT;
    }
    if (parser->size >= 7U && byte == TT_HEAD0 &&
        (command_lengths(parser->data[2], parser->data[3]) & (1UL << parser->size)) != 0U &&
        Legacy_Valid(parser->data, parser->size)) {
        const LegacyParseResult result = finish_command(parser, command);
        (void)accept_header(parser, byte);
        return result;
    }
    parser->data[parser->size++] = byte;
    if (parser->size < 4U) {
        return TT_PARSE_WAIT;
    }
    const uint32_t lengths = command_lengths(parser->data[2], parser->data[3]);
    if ((lengths >> (parser->size + 1U)) != 0U) {
        return TT_PARSE_WAIT;
    }
    return finish_command(parser, command);
}

LegacyParseResult Legacy_ParseIdle(LegacyParser *parser, uint32_t now, LegacyCommand *command)
{
    if ((parser->size != 0U) && ((uint32_t)(now - parser->last_byte_ms) >= LEGACY_IDLE_MS)) {
        return finish_command(parser, command);
    }
    return TT_PARSE_WAIT;
}

LegacyParseResult Legacy_ParseTracking(LegacyParser *parser, uint8_t byte, uint32_t now, int16_t error[2])
{
    if ((uint32_t)(now - parser->last_byte_ms) >= LEGACY_IDLE_MS) {
        parser->size = 0;
    }
    parser->last_byte_ms = now;
    if (!accept_header(parser, byte)) {
        return TT_PARSE_WAIT;
    }
    parser->data[parser->size++] = byte;
    if (parser->size != TT_TRACK_FRAME_SIZE) {
        return TT_PARSE_WAIT;
    }
    parser->size = 0;
    if ((parser->data[2] != TT_MODE_TRACK) || !Legacy_Valid(parser->data, TT_TRACK_FRAME_SIZE)) {
        (void)accept_header(parser, byte);
        return TT_PARSE_INVALID;
    }
    error[AXIS_SP] = (int16_t)Protocol_GetU16(parser->data + 3);
    error[AXIS_FY] = (int16_t)Protocol_GetU16(parser->data + 5);
    return TT_PARSE_COMMAND;
}
