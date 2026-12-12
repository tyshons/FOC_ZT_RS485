#include "tracking.h"

#include "legacy_protocol.h"
#include "slave_app.h"

#define TRACKING_SPEED_LIMIT_RPM 5.0f

static PID_TypeDef tracking_pid = {
    .Kp = 0.10f,
    .output_min = -TRACKING_SPEED_LIMIT_RPM,
    .output_max = TRACKING_SPEED_LIMIT_RPM,
    .integral_limit = TRACKING_SPEED_LIMIT_RPM,
    .low_pass_filter_time_constant = 0.01f,
};

static uint32_t last_update_ms;
static int16_t tracking_error;
static bool enabled;
static bool target_valid;
static bool updated;
static bool output_active;

static void stop_motion(void)
{
    if (output_active) {
        FOC_SetSpeedTarget(LOCAL_AXIS, 0.0f);
        output_active = false;
    }
    PID_Reset(&tracking_pid);
}

void Tracking_Init(void)
{
    PID_Init(&tracking_pid);
}

void Tracking_Reset(void)
{
    enabled = false;
    target_valid = false;
    updated = false;
    output_active = false;
    PID_Reset(&tracking_pid);
}

void Tracking_Task(void)
{
    if (!enabled) {
        return;
    }
    const uint32_t now = HAL_GetTick();
    if (!target_valid || (uint32_t)(now - last_update_ms) > TT_TRACK_TIMEOUT_MS) {
        stop_motion();
        return;
    }
    if (updated) {
        updated = false;
        const float rpm = PID_Update(&tracking_pid, (float)tracking_error, now * 1000U);
        FOC_SetSpeedTarget(LOCAL_AXIS, rpm);
        output_active = true;
    }
}

void Tracking_SetEnabled(uint8_t enable)
{
    enabled = (enable != 0U);
    target_valid = false;
    updated = false;
    stop_motion();
    if (enabled) {
        FOC_SetSpeedTarget(LOCAL_AXIS, 0.0f);
    } else {
        const float actual = LOCAL_AXIS == FOC_AXIS_FY ? current_angle_fy : current_angle_sp;
        FOC_SetPositionTarget(LOCAL_AXIS, actual);
    }
}

uint8_t Tracking_IsEnabled(void)
{
    return enabled;
}

void Tracking_InputUpdate(int16_t error, bool valid)
{
    tracking_error = error;
    target_valid = valid;
    updated = true;
    last_update_ms = HAL_GetTick();
}

PID_TypeDef *Tracking_GetPid(FOC_Axis axis)
{
    return (axis == LOCAL_AXIS) ? &tracking_pid : NULL;
}
