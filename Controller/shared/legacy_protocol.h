#ifndef LEGACY_PROTOCOL_H
#define LEGACY_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

enum {
    TT_HEAD0 = 0xA5, TT_HEAD1 = 0x5A, TT_TAIL0 = 0x0D, TT_TAIL1 = 0x0A,
    TT_MODE_DISABLE = 0, TT_MODE_ENABLE = 1, TT_MODE_SERVO = 2,
    TT_MODE_TRACK = 3, TT_MODE_EXT = 5,
    TT_FUNC_PID = 0, TT_FUNC_ANGLE = 1, TT_FUNC_SPEED = 2,
    TT_TRACK_FUNC_PID = 3, TT_TRACK_FUNC_ENABLE = 4,
    TT_EXT_PID_QUERY = 0x10, TT_EXT_PID_REPORT = 0x11,
    TT_EXT_TELEMETRY_REPORT = 0x12, TT_EXT_TARGET_QUERY = 0x13,
    TT_EXT_TARGET_REPORT = 0x14, TT_EXT_EXPERIMENT_CONFIG = 0x15,
    TT_EXT_EXPERIMENT_REPORT = 0x16, TT_EXT_SPEED_REPORT = 0x17,
    TT_EXT_HEALTH_REPORT = 0x18, TT_EXT_ADC_DIAGNOSTIC_REPORT = 0x19,
    TT_EXT_SWEEP_RESULT_REPORT = 0x1A, TT_EXT_ESO_CONFIG = 0x1B,
    TT_EXT_ESO_REPORT = 0x1C, TT_EXT_LFF_REPORT = 0x1D,
    TT_EXT_LFF_ORDER_REPORT = 0x1E, TT_EXT_LFF_TABLE_REPORT = 0x1F,
    TT_EXT_ELECTRICAL_CALIBRATION = 0x20, TT_EXT_ELECTRICAL_CALIBRATION_REPORT = 0x21,
    TT_EXT_CONFIG = 0x22,
    TT_MAX_COMMAND = 21,
    TT_STATUS_PERIOD_MS = 50,
    TT_TRACK_FRAME_SIZE = 10,
    TT_TRACK_TIMEOUT_MS = 150
};

typedef struct {
    uint8_t data[TT_MAX_COMMAND];
    uint8_t size;
    uint32_t last_byte_ms;
} LegacyParser;

typedef struct {
    uint8_t data[TT_MAX_COMMAND];
    uint8_t size;
} LegacyCommand;

typedef enum { TT_PARSE_WAIT, TT_PARSE_COMMAND, TT_PARSE_INVALID } LegacyParseResult;

bool Legacy_Valid(const uint8_t *frame, uint8_t size);
void Legacy_Finish(uint8_t *frame, uint8_t size);
uint8_t Legacy_ReportSize(uint8_t function);
LegacyParseResult Legacy_ParseByte(LegacyParser *parser, uint8_t byte, uint32_t now, LegacyCommand *command);
LegacyParseResult Legacy_ParseIdle(LegacyParser *parser, uint32_t now, LegacyCommand *command);
LegacyParseResult Legacy_ParseTracking(LegacyParser *parser, uint8_t byte, uint32_t now, int16_t error[2]);

#endif
