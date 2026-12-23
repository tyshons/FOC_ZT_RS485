#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "legacy_protocol.h"
#include "master_app.h"
#include "rs485_protocol.h"

typedef struct {
    uint8_t data[RS_CAPACITY + RS_OVERHEAD];
    uint16_t read;
    uint16_t size;
} Input;

static Input input[PORT_COUNT];
static uint32_t tick;
static uint32_t bus_due, extra_ms, motion_count;
static bool lose_position_ack, lose_poll_ack, exercising;
static uint32_t pair_start, max_skew;
extern volatile uint32_t bus_timeouts, bus_queue_peak, bus_host_expiries;
static RsParser node_parser;
static AxisSnapshot snapshots[AXIS_COUNT];
static bool connected[AXIS_COUNT] = {true, true};
static unsigned enable_count[AXIS_COUNT];
static unsigned stop_count[AXIS_COUNT];
static int16_t tracked[AXIS_COUNT];
static unsigned pid_reports;
static unsigned speed_reports;
static unsigned extended_reports;
static uint8_t recent_health[AXIS_COUNT];
static uint8_t target_mask;
static float reported_target[AXIS_COUNT];
static bool seen_calibration;
static LegacyCommand axis_commands[AXIS_COUNT];

uint32_t MasterIo_Now(void) { return tick; }
void MasterIo_Init(void) {}
void MasterIo_Service(void) {}
uint32_t MasterIo_RxErrors(uint8_t port) { (void)port; return 0; }

bool MasterIo_GetByte(uint8_t port, uint8_t *byte)
{
    Input *stream = &input[port];
    if (stream->read >= stream->size || (port == PORT_BUS && tick < bus_due)) {
        return false;
    }
    *byte = stream->data[stream->read++];
    return true;
}

bool MasterIo_SendHost(const uint8_t *data, uint16_t size)
{
    assert(data[0] == TT_HEAD0 && data[1] == TT_HEAD1);
    if (size == 12) {
        assert(data[10] == TT_TAIL0 && data[11] == TT_TAIL1);
        assert(Protocol_GetFloat(data + 2) == snapshots[AXIS_SP].angle);
        return true;
    }
    assert(Legacy_Valid(data, (uint8_t)size));
    assert(Legacy_ReportSize(data[3]) == size);
    switch (data[3]) {
        case TT_EXT_HEALTH_REPORT:
            recent_health[AXIS_SP] = data[4];
            recent_health[AXIS_FY] = data[5];
            break;
        case TT_EXT_TARGET_REPORT:
            target_mask = data[4];
            reported_target[AXIS_SP] = Protocol_GetFloat(data + 5);
            reported_target[AXIS_FY] = Protocol_GetFloat(data + 9);
            break;
        case TT_EXT_PID_REPORT:
            assert(data[5] == AXIS_FY);
            ++pid_reports;
            break;
        case TT_EXT_SPEED_REPORT:
            assert(data[4] == 1U && data[5] == AXIS_SP);
            ++speed_reports;
            break;
        case TT_EXT_ELECTRICAL_CALIBRATION_REPORT:
            if (exercising) break;
            assert(data[4] == 0x02 && data[5] == 1 && data[6] == AXIS_FY && data[7] == 1);
            assert(Protocol_GetFloat(data + 20) == 142.85f);
            seen_calibration = true;
            break;
        case TT_EXT_LFF_TABLE_REPORT:
            ++extended_reports;
            break;
        default:
            break;
    }
    return true;
}

static void fake_reply(RsPacket *reply, uint8_t type)
{
    const uint8_t size = Legacy_ReportSize(type);
    uint8_t *data = reply->data + reply->size;
    assert(reply->size + size <= RS_CAPACITY);
    memset(data, 0, size);
    data[2] = TT_MODE_EXT;
    data[3] = type;
    if (type == TT_EXT_PID_REPORT || type == TT_EXT_SPEED_REPORT) {
        data[4] = 1;
        data[5] = reply->axis;
    } else if (type == TT_EXT_ELECTRICAL_CALIBRATION_REPORT) {
        data[5] = 1;
        data[6] = reply->axis;
        data[7] = 1;
    }
    Legacy_Finish(data, size);
    reply->size += size;
}

bool MasterIo_SendBus(uint8_t *data, uint16_t size)
{
    Input *stream = &input[PORT_BUS];
    assert(stream->read == stream->size);

    RsPacket request;
    for (uint16_t i = 0; i < size; ++i) {
        assert(Rs_Parse(&node_parser, data[i], tick, &request) == (i == size - 1U));
    }
    const uint8_t axis = request.axis;
    if (!connected[axis]) {
        return true;
    }

    RsPacket reply = {
        .axis = axis, .kind = request.kind | RS_RESPONSE,
        .sequence = request.sequence, .size = RS_SNAPSHOT_SIZE,
    };
    AxisSnapshot *snapshot = &snapshots[axis];
    if (request.kind == RS_POLL) {
        if ((request.data[4] & RS_TRACK_VALID) != 0U) {
            tracked[axis] = (int16_t)Protocol_GetU16(request.data + 2);
        }
    } else {
        const uint8_t *frame = request.data;
        assert(Legacy_Valid(frame, request.size));
        axis_commands[axis].size = request.size;
        memcpy(axis_commands[axis].data, frame, request.size);
        switch (frame[2]) {
            case TT_MODE_ENABLE:
                assert(frame[3] == axis);
                ++enable_count[axis];
                snapshot->power = 2;
                break;
            case TT_MODE_DISABLE:
                assert(frame[3] == axis);
                ++stop_count[axis];
                snapshot->power = 0;
                snapshot->flags = 0;
                break;
            case TT_MODE_SERVO:
                assert(frame[4] == axis);
                if (frame[3] == TT_FUNC_ANGLE) {
                    ++motion_count;
                    if (axis == AXIS_SP) pair_start = tick;
                    else if (tick - pair_start > max_skew) max_skew = tick - pair_start;
                    snapshot->position_target = Protocol_GetFloat(frame + 5);
                    snapshot->flags |= RS_TARGET_VALID;
                } else if (frame[3] == TT_FUNC_SPEED) {
                    fake_reply(&reply, TT_EXT_SPEED_REPORT);
                }
                break;
            case TT_MODE_EXT:
                if (frame[3] == TT_EXT_PID_QUERY) {
                    assert(frame[5] == axis && frame[6] == 0xFF);
                    for (unsigned i = 0; i < 4; ++i) {
                        fake_reply(&reply, TT_EXT_PID_REPORT);
                    }
                } else if (frame[3] == TT_EXT_ELECTRICAL_CALIBRATION) {
                    assert(frame[5] == axis);
                    snapshot->flags |= RS_CAL_ACTIVE;
                    fake_reply(&reply, TT_EXT_ELECTRICAL_CALIBRATION_REPORT);
                } else {
                    assert(frame[3] == TT_EXT_LFF_TABLE_REPORT && axis == AXIS_SP);
                    fake_reply(&reply, TT_EXT_LFF_TABLE_REPORT);
                }
                break;
            default:
                assert(!"unexpected command");
        }
    }
    Rs_WriteSnapshot(reply.data, snapshot);
    stream->size = (uint16_t)Rs_Encode(stream->data, &reply);
    stream->read = 0;
    if ((request.kind == RS_POLL && lose_poll_ack) ||
        (request.kind == RS_LEGACY && request.data[2] == TT_MODE_SERVO &&
         request.data[3] == TT_FUNC_ANGLE && lose_position_ack)) {
        stream->size = 0;
        if (request.kind == RS_POLL) lose_poll_ack = false;
        else lose_position_ack = false;
    }
    bus_due = tick + extra_ms + 3U + (size + stream->size) / 12U;
    return true;
}

static void run(uint32_t ms)
{
    const uint32_t end = tick + ms;
    while (tick != end) {
        Master_Task();
        ++tick;
    }
}

static void host_command(const uint8_t *command, uint8_t size)
{
    Input *host = &input[PORT_HOST];
    assert(host->size == host->read);
    memcpy(host->data, command, size);
    Legacy_Finish(host->data, size);
    host->size = size;
    host->read = 0;
}

static void test_parser(void)
{
    const uint8_t known[] = "123456789";
    assert(Protocol_Crc16(known, sizeof(known) - 1U) == 0x4B37);

    uint8_t frame[] = {0, 0, TT_MODE_SERVO, TT_FUNC_ANGLE, AXIS_SP,
                       0x0D, 0x0A, 0xA5, 0x42, 0, 0, 0};
    Legacy_Finish(frame, sizeof(frame));
    LegacyParser parser = {0};
    LegacyCommand command;
    for (unsigned i = 0; i < sizeof(frame); ++i) {
        assert(Legacy_ParseByte(&parser, frame[i], 1, &command) == TT_PARSE_WAIT);
    }
    assert(Legacy_ParseIdle(&parser, 5, &command) == TT_PARSE_COMMAND);
    assert(command.size == sizeof(frame) && !memcmp(command.data, frame, sizeof(frame)));

    RsPacket input_packet = {.axis = AXIS_FY, .kind = RS_LEGACY, .sequence = 180, .size = 12};
    memcpy(input_packet.data, frame, sizeof(frame));
    uint8_t packet[RS_CAPACITY + RS_OVERHEAD];
    const size_t size = Rs_Encode(packet, &input_packet);
    packet[10] ^= 0x80;
    RsParser rs = {0};
    for (size_t i = 0; i < size; ++i) {
        assert(!Rs_Parse(&rs, packet[i], 5, &input_packet));
    }
}

int main(void)
{
    test_parser();
    snapshots[AXIS_SP] = (AxisSnapshot){.angle = 124.5f, .offset = 96.0f, .power = 2};
    snapshots[AXIS_FY] = (AxisSnapshot){.angle = 5.25f, .offset = 142.85f};
    Master_Init();
    run(140);
    assert(stop_count[AXIS_SP] == 1 && stop_count[AXIS_FY] == 1);

    uint8_t enable[] = {0, 0, TT_MODE_ENABLE, AXIS_FY, 0, 0, 0};
    host_command(enable, sizeof(enable));
    run(70);
    assert(enable_count[AXIS_FY] == 1 && enable_count[AXIS_SP] == 0);

    enable[3] = AXIS_SP;
    host_command(enable, sizeof(enable));
    run(70);
    enable[3] = AXIS_FY;
    uint8_t position[15] = {0, 0, TT_MODE_SERVO, TT_FUNC_ANGLE};
    Protocol_PutFloat(position + 4, 245.0f);
    Protocol_PutFloat(position + 8, 6.0f);
    host_command(position, sizeof(position));
    run(110);
    uint8_t query[] = {0, 0, TT_MODE_EXT, TT_EXT_TARGET_QUERY, 0, 0, 0};
    host_command(query, sizeof(query));
    run(30);
    assert(target_mask == 3 && reported_target[AXIS_SP] == 245.0f && reported_target[AXIS_FY] == 6.0f);

    uint8_t pid[] = {0, 0, TT_MODE_EXT, TT_EXT_PID_QUERY, TT_MODE_SERVO, AXIS_FY, 0xFF, 0, 0, 0};
    host_command(pid, sizeof(pid));
    run(90);
    assert(pid_reports == 4);

    uint8_t calibration[13] = {0, 0, TT_MODE_EXT, TT_EXT_ELECTRICAL_CALIBRATION, 1, AXIS_FY};
    host_command(calibration, sizeof(calibration));
    run(90);
    assert(seen_calibration);

    uint8_t lff[9] = {0, 0, TT_MODE_EXT, TT_EXT_LFF_TABLE_REPORT};
    host_command(lff, sizeof(lff));
    run(90);
    assert(extended_reports == 1);

    Input *track = &input[PORT_TRACK];
    track->data[2] = TT_MODE_TRACK;
    Protocol_PutU16(track->data + 3, 12);
    Protocol_PutU16(track->data + 5, (uint16_t)-9);
    Legacy_Finish(track->data, TT_TRACK_FRAME_SIZE);
    /* Drop noise and a bad checksum before accepting the next good frame. */
    memcpy(track->data + TT_TRACK_FRAME_SIZE, track->data, TT_TRACK_FRAME_SIZE);
    track->data[7] ^= 1;
    memmove(track->data + 1, track->data, 2 * TT_TRACK_FRAME_SIZE);
    track->data[0] = 0x55;
    track->size = 1 + 2 * TT_TRACK_FRAME_SIZE;
    run(90);
    assert(tracking_diag.bytes == 21 && tracking_diag.valid_frames == 1);
    assert(tracking_diag.invalid_frames == 1 && tracking_diag.rx_errors == 0);
    assert(tracking_diag.x == 12 && tracking_diag.y == -9);
    assert(tracking_diag.last_byte_ms == tracking_diag.last_valid_ms);
    assert(tracked[AXIS_SP] == 12 && tracked[AXIS_FY] == -9);

    connected[AXIS_FY] = false;
    run(200);
    assert(recent_health[AXIS_FY] == RS_LINK_FAULT && recent_health[AXIS_SP] == 0);
    host_command(enable, sizeof(enable));
    run(40);
    uint8_t speed[12] = {0, 0, TT_MODE_SERVO, TT_FUNC_SPEED, AXIS_SP};
    Protocol_PutFloat(speed + 5, -2.0f);
    host_command(speed, sizeof(speed));
    run(250);
    assert(speed_reports == 1);
    assert(Protocol_GetFloat(axis_commands[AXIS_SP].data + 5) == -2.0f);

    connected[AXIS_FY] = true;
    run(300);
    assert(recent_health[AXIS_FY] == 0 && stop_count[AXIS_FY] == 2);
    assert(enable_count[AXIS_FY] == 1 && snapshots[AXIS_FY].power == 0);
    snapshots[0].flags = snapshots[1].flags = 0;
    exercising = true;
    for (unsigned a = 0; a < 2; ++a) {
        enable[3] = a;
        host_command(enable, sizeof(enable));
        run(100);
    }
    lose_poll_ack = true;
    run(150);
    assert(!lose_poll_ack && snapshots[0].power == 2 && snapshots[1].power == 2);
    extra_ms = 3;
    motion_count = max_skew = 0;
    for (int i = 0; i < 500; ++i) {
        Protocol_PutFloat(position + 4, (float)(i % 300));
        host_command(position, sizeof(position));
        run(20);
    }
    run(200);
    printf("stress: motions=%u peak=%u skew=%u ms\n",
           (unsigned)motion_count, (unsigned)bus_queue_peak, (unsigned)max_skew);
    assert(motion_count > 200 && bus_queue_peak <= 4 && max_skew <= 15);
    assert(snapshots[0].position_target == 199.0f);
    extra_ms = 0;
    lose_position_ack = true;
    host_command(position, sizeof(position));
    run(400);
    assert(!lose_position_ack && !snapshots[0].power && !snapshots[1].power);
    enable[3] = 0;
    host_command(enable, sizeof(enable));
    run(80);
    assert(snapshots[0].power == 2);
    uint8_t stop[7] = {0, 0, TT_MODE_DISABLE, 0};
    Legacy_Finish(stop, sizeof(stop));
    Input *h = &input[PORT_HOST];
    for (unsigned cut = 1; cut < 15; ++cut) {
        const unsigned before = stop_count[0];
        Legacy_Finish(position, 15);
        memcpy(h->data, position, cut);
        memcpy(h->data + cut, stop, 7);
        h->size = cut + 7;
        h->read = 0;
        run(80);
        assert(stop_count[0] > before && !snapshots[0].power);
    }
    host_command(enable, sizeof(enable));
    run(80);
    uint8_t heartbeat[7] = {0, 0, TT_MODE_EXT, TT_EXT_ELECTRICAL_CALIBRATION};
    host_command(heartbeat, 7);
    run(6);
    host_command(heartbeat, 7);
    run(1000);
    assert(snapshots[0].power == 2);
    run(700);
    assert(!snapshots[0].power && bus_host_expiries == 1);
    puts("PASS: legacy framing, routing, replies, tracking and link recovery");
    return 0;
}
