#include "master_app.h"

#include "legacy_protocol.h"
#include "rs485_protocol.h"

#include <math.h>
#include <string.h>

enum { JOB_LIMIT = 24, POLL_INTERVAL_MS = 25, OFFLINE_POLL_MS = 150, MAX_RX_PER_TASK = 256 };

typedef struct {
    AxisSnapshot value;
    uint32_t last_poll_ms;
    bool online;
    bool ready;
    bool stop_pending;
    uint8_t missed_polls;
    uint8_t stop_attempts;
} Axis;

typedef struct {
    LegacyCommand command;
    uint8_t axis;
    bool paired;
    uint32_t queued_ms;
} Job;

typedef struct {
    uint32_t expires;
    uint8_t axis;
    uint8_t kind;
    bool stopping;
    bool paired;
    bool active;
    LegacyCommand command;
} Transfer;

static Axis axes[AXIS_COUNT] = {
    [AXIS_SP] = {.value = {.ssi_age = UINT32_MAX, .offset = 96.0f}},
    [AXIS_FY] = {.value = {.ssi_age = UINT32_MAX, .offset = 142.85f}},
};
static Job jobs[JOB_LIMIT];
static uint8_t job_count;
static LegacyParser host_parser;
static LegacyParser tracking_parser;
volatile TrackingDiagnostics tracking_diag;
static LegacyCommand host_command;
static RsParser bus_parser;
static RsPacket incoming;
static RsPacket outgoing;
static uint8_t bus_output[RS_CAPACITY + RS_OVERHEAD];
static Transfer transfer;
static uint16_t bus_sequence;
static uint16_t tracking_sequence;
static bool tracking_received;
static int16_t tracking_error[AXIS_COUNT];
static uint32_t tracking_ms;
static uint32_t bus_ready_ms;
static uint32_t status_ms;
static uint32_t valid_host_frames;
static uint32_t invalid_host_frames;
static uint32_t dropped_host_frames;
static uint32_t host_tx_errors;
volatile uint32_t bus_timeouts, bus_queue_peak, bus_max_response_ms, bus_host_expiries;
static uint32_t bus_sent_ms, last_heartbeat, last_query;
static bool heartbeat_armed, query_seen, pair_second, linked_move;
enum { HOST_LEASE_MS = 1500, MAX_STOP_ATTEMPTS = 3, MAX_POLL_LATENESS_MS = 40 };
static uint8_t calibration_action;
static uint8_t calibration_axis = 0xFF;
static uint8_t calibration_accepted = 1;

static void send_host(const uint8_t *data, uint8_t size)
{
    if (!MasterIo_SendHost(data, size)) {
        ++host_tx_errors;
    }
}

static void send_report(uint8_t *data, uint8_t type)
{
    data[2] = TT_MODE_EXT;
    data[3] = type;
    const uint8_t size = Legacy_ReportSize(type);
    Legacy_Finish(data, size);
    send_host(data, size);
}

static uint8_t flag_mask(uint8_t flag)
{
    uint8_t result = 0;
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (axes[axis].online && (axes[axis].value.flags & flag)) {
            result |= 1U << axis;
        }
    }
    return result;
}

static void send_targets(void)
{
    uint8_t report[16];
    report[4] = flag_mask(RS_TARGET_VALID);
    Protocol_PutFloat(report + 5, axes[AXIS_SP].value.position_target);
    Protocol_PutFloat(report + 9, axes[AXIS_FY].value.position_target);
    send_report(report, TT_EXT_TARGET_REPORT);
}

static void send_calibration(void)
{
    uint8_t report[37];
    report[4] = flag_mask(RS_CAL_ACTIVE);
    report[5] = calibration_action;
    report[6] = calibration_axis;
    report[7] = calibration_accepted;
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        const AxisSnapshot *value = &axes[axis].value;
        Protocol_PutFloat(report + 8 + 4U * axis, value->angle);
        Protocol_PutFloat(report + 16 + 4U * axis, value->offset);
        Protocol_PutFloat(report + 24 + 4U * axis, value->calibration_id);
        report[32 + axis] = value->power;
    }
    send_report(report, TT_EXT_ELECTRICAL_CALIBRATION_REPORT);
}

static void send_status(void)
{
    uint8_t position[12] = {TT_HEAD0, TT_HEAD1};
    uint8_t telemetry[33];
    uint8_t health[57];
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        const Axis *node = &axes[axis];
        const AxisSnapshot *value = &node->value;
        Protocol_PutFloat(position + 2 + 4U * axis, value->angle);
        Protocol_PutFloat(telemetry + 4 + 4U * axis, value->speed_deg_s);
        Protocol_PutFloat(telemetry + 12 + 8U * axis, value->iq);
        Protocol_PutFloat(telemetry + 16 + 8U * axis, value->id);
        telemetry[28 + axis] = value->power;
        health[4 + axis] = node->online ? value->fault : RS_LINK_FAULT;
        Protocol_PutU32(health + 6 + 4U * axis, value->ssi_age);
        Protocol_PutU32(health + 14 + 4U * axis, value->ssi_start_errors);
        Protocol_PutU32(health + 22 + 4U * axis, value->ssi_rejected);
        Protocol_PutU32(health + 30 + 4U * axis, value->ssi_errors);
    }
    position[10] = TT_TAIL0;
    position[11] = TT_TAIL1;
    send_host(position, sizeof(position));
    send_report(telemetry, TT_EXT_TELEMETRY_REPORT);
    Protocol_PutU32(health + 38, valid_host_frames);
    Protocol_PutU32(health + 42, invalid_host_frames);
    Protocol_PutU32(health + 46, dropped_host_frames + host_tx_errors);
    Protocol_PutU32(health + 50, MasterIo_RxErrors(PORT_HOST));
    send_report(health, TT_EXT_HEALTH_REPORT);
}

static void cancel_jobs(uint8_t axis)
{
    uint8_t kept = 0;
    pair_second = false;
    for (uint8_t i = 0; i < job_count; ++i) {
        if (jobs[i].axis != axis && !jobs[i].paired) {
            jobs[kept++] = jobs[i];
        }
    }
    job_count = kept;
}

static void request_stop(uint8_t axis)
{
    cancel_jobs(axis);
    axes[axis].stop_pending = true;
    axes[axis].ready = false;
    linked_move = false;
}

static void stop_both(void)
{
    request_stop(AXIS_SP);
    request_stop(AXIS_FY);
}

static void queue_job(uint8_t axis, const LegacyCommand *command)
{
    if (axis >= AXIS_COUNT || !axes[axis].ready || job_count >= JOB_LIMIT) {
        ++dropped_host_frames;
        return;
    }
    jobs[job_count++] = (Job){.command = *command, .axis = axis, .queued_ms = MasterIo_Now()};
    if (job_count > bus_queue_peak) bus_queue_peak = job_count;
}

static void send_failed_calibration(const LegacyCommand *command)
{
    calibration_action = command->data[4];
    calibration_axis = command->data[5];
    calibration_accepted = 0;
    send_calibration();
}

static void route_command(const LegacyCommand *command)
{
    const uint8_t *frame = command->data;
    const uint8_t mode = frame[2];
    const uint8_t function = frame[3];
    if (mode == TT_MODE_DISABLE) {
        if (function < AXIS_COUNT) {
            if (pair_second || (transfer.active && transfer.paired)) stop_both();
            else request_stop(function);
        }
        return;
    }
    if (mode == TT_MODE_ENABLE) {
        queue_job(function, command);
        return;
    }
    if (mode == TT_MODE_SERVO) {
        if (function == TT_FUNC_ANGLE && command->size == 15U) {
            if (!isfinite(Protocol_GetFloat(frame+4)) || !isfinite(Protocol_GetFloat(frame+8)) ||
                axes[0].value.power != 2U || axes[1].value.power != 2U ||
                (axes[0].value.flags & RS_CAL_ACTIVE) || (axes[1].value.flags & RS_CAL_ACTIVE)) {
                ++dropped_host_frames;
                return;
            }
            /* Replace only a complete, unsent pair at the queue tail. Never
             * merge across a mode, enable, stop or calibration boundary. */
            if (job_count >= 2 && jobs[job_count - 2].paired &&
                jobs[job_count - 2].axis == AXIS_SP && jobs[job_count - 1].paired &&
                jobs[job_count - 2].command.data[2] == TT_MODE_SERVO) {
                job_count -= 2;
            }
            if (!axes[AXIS_SP].ready || !axes[AXIS_FY].ready || job_count + 2U > JOB_LIMIT) {
                ++dropped_host_frames;
                return;
            }
            for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
                LegacyCommand single = {.size = 12, .data = {0, 0, TT_MODE_SERVO, TT_FUNC_ANGLE, axis}};
                memcpy(single.data + 5, frame + 4 + 4U * axis, 4);
                Legacy_Finish(single.data, single.size);
                queue_job(axis, &single);
                jobs[job_count - 1].paired = true;
            }
        } else {
            queue_job(function <= TT_FUNC_SPEED ? frame[4] : AXIS_SP, command);
        }
        return;
    }
    if (mode == TT_MODE_TRACK) {
        if (function == TT_TRACK_FUNC_ENABLE) {
            if (!axes[0].ready || !axes[1].ready || job_count + 2U > JOB_LIMIT) {
                ++dropped_host_frames;
                if (!frame[4]) stop_both();
                return;
            }
            for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
                queue_job(i, command);
                jobs[job_count - 1].paired = true;
            }
        } else {
            queue_job(function == TT_TRACK_FUNC_PID ? frame[4] : AXIS_SP, command);
        }
        return;
    }
    if (mode != TT_MODE_EXT) {
        return;
    }
    switch (function) {
        case TT_EXT_TARGET_QUERY:
            send_targets();
            break;
        case TT_EXT_PID_QUERY:
            queue_job(frame[5], command);
            break;
        case TT_EXT_ADC_DIAGNOSTIC_REPORT:
            queue_job(command->size == 7U ? AXIS_SP : frame[4], command);
            break;
        case TT_EXT_CONFIG:
            queue_job(frame[4], command);
            break;
        case TT_EXT_ELECTRICAL_CALIBRATION:
            if (command->size == 7U) {
                /* The matching GUI sends two existing read-only queries
                 * back to back. A lone legacy query does not opt in. */
                const uint32_t now = MasterIo_Now();
                if (query_seen && now - last_query <= 20U) {
                    heartbeat_armed = true;
                    last_heartbeat = now;
                }
                query_seen = true;
                last_query = now;
                send_calibration();
            } else if (frame[5] < AXIS_COUNT && axes[frame[5]].ready && job_count < JOB_LIMIT) {
                queue_job(frame[5], command);
            } else {
                ++dropped_host_frames;
                send_failed_calibration(command);
            }
            break;
        default:
            queue_job(AXIS_SP, command);
            break;
    }
}

static void accept_parsed(LegacyParseResult result)
{
    if (result == TT_PARSE_COMMAND) {
        ++valid_host_frames;
        route_command(&host_command);
    } else if (result == TT_PARSE_INVALID) {
        ++invalid_host_frames;
    }
}

static void service_host(uint32_t now)
{
    uint8_t byte;
    for (uint16_t i = 0; i < MAX_RX_PER_TASK && MasterIo_GetByte(PORT_HOST, &byte); ++i) {
        accept_parsed(Legacy_ParseByte(&host_parser, byte, now, &host_command));
    }
    accept_parsed(Legacy_ParseIdle(&host_parser, now, &host_command));
    for (uint16_t i = 0; i < MAX_RX_PER_TASK && MasterIo_GetByte(PORT_TRACK, &byte); ++i) {
        ++tracking_diag.bytes;
        tracking_diag.last_byte_ms = now;
        const LegacyParseResult result = Legacy_ParseTracking(&tracking_parser, byte, now, tracking_error);
        if (result == TT_PARSE_COMMAND) {
            ++tracking_sequence;
            tracking_received = true;
            tracking_ms = now;
            tracking_diag.x = tracking_error[AXIS_SP];
            tracking_diag.y = tracking_error[AXIS_FY];
            tracking_diag.last_valid_ms = now;
            ++tracking_diag.valid_frames;
        } else if (result == TT_PARSE_INVALID) {
            ++tracking_diag.invalid_frames;
        }
    }
    tracking_diag.rx_errors = MasterIo_RxErrors(PORT_TRACK);
}

static bool adc_recalibration(const LegacyCommand *command)
{
    if ((command->size == 9U) && command->data[2] == TT_MODE_EXT &&
        command->data[3] == TT_EXT_ADC_DIAGNOSTIC_REPORT && command->data[5] == 1U) {
        return true;
    }
    if ((command->size == 9U) && command->data[2] == TT_MODE_EXT &&
        command->data[3] == TT_EXT_CONFIG &&
        (command->data[5] == 1U || command->data[5] == 2U)) {
        return true;
    }
    return false;
}

static bool is_calibration_action(const LegacyCommand *command)
{
    return command->size == 13U && command->data[2] == TT_MODE_EXT &&
           command->data[3] == TT_EXT_ELECTRICAL_CALIBRATION;
}

static bool send_request(uint8_t axis, uint32_t now, const LegacyCommand *command, bool stop)
{
    outgoing.axis = axis;
    outgoing.sequence = bus_sequence + 1U;
    if (command == NULL) {
        outgoing.kind = RS_POLL;
        outgoing.size = RS_POLL_SIZE;
        Protocol_PutU16(outgoing.data, tracking_sequence);
        Protocol_PutU16(outgoing.data + 2, (uint16_t)tracking_error[axis]);
        const bool tracking_fresh = tracking_received &&
                                    (uint32_t)(now - tracking_ms) < TT_TRACK_TIMEOUT_MS;
        outgoing.data[4] = (tracking_fresh && axes[axis].ready ? RS_TRACK_VALID : 0) |
                           (axes[axis].ready ? RS_MASTER_READY : 0);
    } else {
        outgoing.kind = RS_LEGACY;
        outgoing.size = command->size;
        memcpy(outgoing.data, command->data, command->size);
    }
    const uint16_t size = (uint16_t)Rs_Encode(bus_output, &outgoing);
    if (!MasterIo_SendBus(bus_output, size)) {
        return false;
    }
    ++bus_sequence;
    bus_sent_ms = now;
    transfer.paired = false;
    const uint32_t timeout = command && adc_recalibration(command) ?
                             RS_CAL_RESPONSE_MS : RS_NORMAL_RESPONSE_MS;
    const uint32_t transmit_ms = ((uint32_t)size * 10000U + RS_BAUD - 1U) / RS_BAUD;
    transfer.expires = now + transmit_ms + timeout;
    transfer.axis = axis;
    transfer.kind = outgoing.kind;
    transfer.stopping = stop;
    transfer.active = true;
    if (command) {
        transfer.command = *command;
    } else {
        transfer.command.size = 0;
        axes[axis].last_poll_ms = now;
    }
    return true;
}

static void forward_replies(const RsPacket *packet)
{
    uint8_t offset = RS_SNAPSHOT_SIZE;
    bool calibration_report = false;
    while ((uint16_t)offset + 7U <= packet->size) {
        const uint8_t *frame = packet->data + offset;
        const uint8_t size = Legacy_ReportSize(frame[3]);
        if (!size || (uint16_t)offset + size > packet->size || !Legacy_Valid(frame, size) ||
            frame[2] != TT_MODE_EXT) {
            break;
        }
        if (frame[3] == TT_EXT_ELECTRICAL_CALIBRATION_REPORT) {
            calibration_action = frame[5];
            calibration_axis = frame[6];
            calibration_accepted = frame[7];
            send_calibration();
            calibration_report = true;
        } else {
            send_host(frame, size);
        }
        offset += size;
    }
    if (!calibration_report && is_calibration_action(&transfer.command)) {
        send_failed_calibration(&transfer.command);
    }
}

static void accept_bus(uint32_t now)
{
    if (!transfer.active || (int32_t)(now - transfer.expires) >= 0 ||
        transfer.axis != incoming.axis ||
        incoming.kind != (transfer.kind | RS_RESPONSE) ||
        incoming.sequence != bus_sequence || incoming.size < RS_SNAPSHOT_SIZE) {
        return;
    }
    Axis *axis = &axes[incoming.axis];
    const uint32_t elapsed = now - bus_sent_ms;
    if (elapsed > bus_max_response_ms) bus_max_response_ms = elapsed;
    AxisSnapshot candidate;
    Rs_ReadSnapshot(&candidate, incoming.data);
    if (!isfinite(candidate.angle) || candidate.angle < 0 || candidate.angle >= 360 ||
        !isfinite(candidate.speed_deg_s) || !isfinite(candidate.iq) ||
        !isfinite(candidate.id) || candidate.power > 2U) {
        /* Leave the request pending for normal timeout handling. */
        return;
    }
    axis->missed_polls = 0;
    axis->value = candidate;
    if (axis->value.fault == RS_LINK_FAULT && !transfer.stopping) {
        /* A rebooted slave requires a new disable handshake, even when
         * its first identifying response arrives before a master timeout. */
        if (linked_move) stop_both();
        else request_stop(incoming.axis);
    }
    if (linked_move && (axis->value.fault ||
        (transfer.paired && transfer.command.data[2] == TT_MODE_SERVO &&
         (axis->value.power != 2U || !(axis->value.flags & RS_TARGET_VALID))))) stop_both();
    if (!axis->online) {
        axis->online = true;
        axis->stop_pending = true;
    }
    if (transfer.stopping) {
        axis->stop_pending = axis->value.power != 0U;
        axis->ready = !axis->stop_pending;
        if (axis->ready) axis->stop_attempts = 0;
        else if (++axis->stop_attempts >= MAX_STOP_ATTEMPTS) {
            axis->online = false;
            axis->stop_attempts = 0;
        }
    }
    if (transfer.kind == RS_LEGACY) {
        forward_replies(&incoming);
    }
    transfer.active = false;
    bus_ready_ms = now + RS_TURNAROUND_MS;
}

static void expire_request(uint32_t now)
{
    if (!transfer.active || (int32_t)(now - transfer.expires) < 0) {
        return;
    }
    Axis *axis = &axes[transfer.axis];
    ++bus_timeouts;
    transfer.active = false;
    bus_ready_ms = now + RS_TURNAROUND_MS;
    /* Retry only reads and idempotent disable. Never replay an uncertain move. */
    if (axis->online && transfer.kind == RS_POLL && !axis->stop_pending &&
        ++axis->missed_polls < 2U) {
        axis->last_poll_ms = now - POLL_INTERVAL_MS - MAX_POLL_LATENESS_MS;
        return;
    }
    if (transfer.stopping && ++axis->stop_attempts < MAX_STOP_ATTEMPTS) return;
    axis->stop_attempts = 0;
    if (transfer.paired || linked_move) stop_both();
    axis->online = false;
    axis->ready = false;
    axis->stop_pending = true;
    axis->value.power = 0;
    axis->value.flags = 0;
    axis->value.speed_deg_s = 0.0f;
    axis->value.iq = 0.0f;
    axis->value.id = 0.0f;
    axis->value.calibration_id = 0.0f;
    axis->value.ssi_age = UINT32_MAX;
    if (is_calibration_action(&transfer.command)) {
        send_failed_calibration(&transfer.command);
    }
    cancel_jobs(transfer.axis);
    transfer.active = false;
    bus_ready_ms = now + RS_TURNAROUND_MS;
}

static void schedule_request(uint32_t now)
{
    if (transfer.active || (int32_t)(now - bus_ready_ms) < 0) {
        return;
    }
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (axes[axis].online && axes[axis].stop_pending) {
            LegacyCommand disable = {.size = 7, .data = {0, 0, TT_MODE_DISABLE, axis}};
            Legacy_Finish(disable.data, disable.size);
            (void)send_request(axis, now, &disable, true);
            return;
        }
    }
    if (job_count && !pair_second) {
        const LegacyCommand *front = &jobs[0].command;
        const uint8_t mode = front->data[2];
        const bool starts_motion = mode == TT_MODE_ENABLE ||
            (mode == TT_MODE_SERVO && (front->data[3] == TT_FUNC_SPEED ||
                                      front->data[3] == TT_FUNC_ANGLE)) ||
            (mode == TT_MODE_TRACK && front->data[3] == TT_TRACK_FUNC_ENABLE) ||
            (is_calibration_action(front) && front->data[4] == 1U);
        if (starts_motion && now - jobs[0].queued_ms > 250U) {
            ++dropped_host_frames;
            if (jobs[0].paired || linked_move) stop_both();
            else request_stop(jobs[0].axis);
            return;
        }
    }
    uint8_t due_axis = AXIS_COUNT;
    uint32_t max_lateness = 0U;
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        const uint32_t age = now - axes[axis].last_poll_ms;
        const uint32_t interval = axes[axis].online ? POLL_INTERVAL_MS : OFFLINE_POLL_MS;
        if (age >= interval && (due_axis == AXIS_COUNT || age - interval > max_lateness)) {
            due_axis = axis;
            max_lateness = age - interval;
        }
    }
    /* Never starve commands behind the two periodic polls. Bound polling
     * lateness too. A started pair gets the next non-stop bus slot. */
    if (due_axis != AXIS_COUNT && !pair_second &&
        (job_count == 0U || max_lateness >= MAX_POLL_LATENESS_MS)) {
        (void)send_request(due_axis, now, NULL, false);
    } else if (job_count != 0U && send_request(jobs[0].axis, now, &jobs[0].command, false)) {
        transfer.paired = jobs[0].paired;
        pair_second = transfer.paired && jobs[0].axis == AXIS_SP;
        if (transfer.paired) linked_move = true;
        else if (jobs[0].command.data[2] == TT_MODE_SERVO &&
                 jobs[0].command.data[3] != TT_FUNC_PID) linked_move = false;
        --job_count;
        memmove(jobs, jobs + 1, job_count * sizeof(jobs[0]));
    }
}

void Master_Init(void)
{
    MasterIo_Init();
    const uint32_t now = MasterIo_Now();
    for (uint8_t axis = 0; axis < AXIS_COUNT; ++axis) {
        axes[axis].last_poll_ms = now - OFFLINE_POLL_MS;
    }
    bus_ready_ms = now;
    status_ms = now;
}

void Master_Task(void)
{
    MasterIo_Service();
    const uint32_t now = MasterIo_Now();
    uint8_t byte;
    for (uint16_t i = 0; i < MAX_RX_PER_TASK && MasterIo_GetByte(PORT_BUS, &byte); ++i) {
        if (Rs_Parse(&bus_parser, byte, now, &incoming)) {
            accept_bus(now);
        }
    }
    expire_request(now);
    if (heartbeat_armed && now - last_heartbeat >= HOST_LEASE_MS) {
        heartbeat_armed = false;
        query_seen = false;
        ++bus_host_expiries;
        stop_both();
    }
    service_host(now);
    schedule_request(now);
    if ((uint32_t)(now - status_ms) >= TT_STATUS_PERIOD_MS) {
        status_ms = now;
        send_status();
    }
}
