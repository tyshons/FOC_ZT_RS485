#include "flash_params.h"

#include "FOC_Control.h"
#include "PID_Control.h"
#include "tracking.h"
#include "runtime_watchdog.h"
#include "slave_app.h"
#include "stm32g4xx_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Last 8 KB of STM32G474VE 512 KB Flash reserved outside linker FLASH (504K):
 *   Slot A: 0x0807E000 (4 KB)
 *   Slot B: 0x0807F000 (4 KB)
 * Supports both Single-Bank (4 KB/page) and Dual-Bank (2 KB/page) automatically.
 */
#define FLASH_PARAMS_SLOT_A_ADDR 0x0807E000UL
#define FLASH_PARAMS_SLOT_B_ADDR 0x0807F000UL
#define FLASH_PARAMS_MAGIC       0x54545031UL /* "TTP1" */
#define FLASH_PARAMS_VERSION     1UL

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sequence;
    float electrical_offset_deg;
    float fy_limit_min_deg;
    float fy_limit_max_deg;
    float pid_servo[4][3]; /* [0]=Iq, [1]=speed, [2]=pos, [3]=Id */
    float pid_track[4][3]; /* [0]=Iq, [1]=speed, [2]=img, [3]=Id */
    uint32_t crc32;
    uint32_t reserved;
} FlashParamsRecord;

_Static_assert((sizeof(FlashParamsRecord) % 8U) == 0U,
               "FlashParamsRecord must be 8-byte aligned for STM32G4 doubleword programming");

static uint8_t s_flash_valid = 0U;
static uint32_t s_flash_sequence = 0U;
static uint8_t s_active_slot = 0U; /* 0 = Slot A, 1 = Slot B */

static uint32_t compute_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0; b < 8U; ++b) {
            if (crc & 1UL) {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            } else {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

static uint8_t pid_triplet_valid(const float p[3])
{
    return isfinite(p[0]) && isfinite(p[1]) && isfinite(p[2]) &&
           p[0] >= 0.0f && p[0] <= 100.0f &&
           p[1] >= 0.0f && p[1] <= 1000.0f &&
           p[2] >= 0.0f && p[2] <= 1.0f;
}

static uint8_t record_is_valid(const FlashParamsRecord *rec)
{
    if (rec->magic != FLASH_PARAMS_MAGIC || rec->version != FLASH_PARAMS_VERSION ||
        rec->sequence == 0UL || rec->sequence == 0xFFFFFFFFUL) {
        return 0U;
    }
    const uint32_t expected = compute_crc32(
        (const uint8_t *)rec, offsetof(FlashParamsRecord, crc32));
    if (rec->crc32 != expected) {
        return 0U;
    }
    if (!isfinite(rec->electrical_offset_deg) ||
        rec->electrical_offset_deg < 0.0f || rec->electrical_offset_deg >= 360.0f) {
        return 0U;
    }
    if (!isfinite(rec->fy_limit_min_deg) || !isfinite(rec->fy_limit_max_deg)) {
        return 0U;
    }
    for (uint8_t i = 0; i < 4U; ++i) {
        if (!pid_triplet_valid(rec->pid_servo[i]) || !pid_triplet_valid(rec->pid_track[i])) {
            return 0U;
        }
    }
    return 1U;
}

static PID_TypeDef *loop_pid_ptr(uint8_t mode_track, uint8_t loop)
{
    const uint8_t is_fy = (LOCAL_AXIS == FOC_AXIS_FY) ? 1U : 0U;
    if (mode_track && loop == 2U) {
        return Tracking_GetPid(LOCAL_AXIS);
    }
    switch (loop) {
        case 0U: return is_fy ? &iq_pid_inst_fy : &iq_pid_inst_sp;
        case 1U: return is_fy ? &speed_pid_inst_fy : &speed_pid_inst_sp;
        case 2U: return is_fy ? &position_pid_inst_fy : &position_pid_inst_sp;
        case 3U: return is_fy ? &id_pid_inst_fy : &id_pid_inst_sp;
        default: return NULL;
    }
}

static void apply_record_to_runtime(const FlashParamsRecord *rec)
{
    (void)FOC_SetElectricalOffset(LOCAL_AXIS, rec->electrical_offset_deg);
    if (LOCAL_AXIS == FOC_AXIS_FY) {
        (void)FOC_SetFySoftLimits(rec->fy_limit_min_deg, rec->fy_limit_max_deg);
    }
    for (uint8_t loop = 0; loop < 4U; ++loop) {
        PID_TypeDef *sp = loop_pid_ptr(0U, loop);
        if (sp != NULL) {
            sp->Kp = rec->pid_servo[loop][0];
            sp->Ki = rec->pid_servo[loop][1];
            sp->Kd = rec->pid_servo[loop][2];
        }
        PID_TypeDef *tp = loop_pid_ptr(1U, loop);
        if (tp != NULL && loop == 2U) {
            tp->Kp = rec->pid_track[loop][0];
            tp->Ki = rec->pid_track[loop][1];
            tp->Kd = rec->pid_track[loop][2];
        }
    }
}

static void capture_runtime_to_record(FlashParamsRecord *rec, uint32_t seq)
{
    memset(rec, 0, sizeof(*rec));
    rec->magic = FLASH_PARAMS_MAGIC;
    rec->version = FLASH_PARAMS_VERSION;
    rec->sequence = seq;
    rec->electrical_offset_deg = FOC_GetElectricalOffset(LOCAL_AXIS);
    FOC_GetFySoftLimits(&rec->fy_limit_min_deg, &rec->fy_limit_max_deg);
    for (uint8_t loop = 0; loop < 4U; ++loop) {
        PID_TypeDef *sp = loop_pid_ptr(0U, loop);
        if (sp != NULL) {
            rec->pid_servo[loop][0] = sp->Kp;
            rec->pid_servo[loop][1] = sp->Ki;
            rec->pid_servo[loop][2] = sp->Kd;
        }
        PID_TypeDef *tp = loop_pid_ptr(1U, loop);
        if (tp != NULL) {
            rec->pid_track[loop][0] = tp->Kp;
            rec->pid_track[loop][1] = tp->Ki;
            rec->pid_track[loop][2] = tp->Kd;
        }
    }
    rec->crc32 = compute_crc32((const uint8_t *)rec, offsetof(FlashParamsRecord, crc32));
}

static uint8_t erase_slot(uint8_t slot)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0UL;
    const uint8_t dual_bank = (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0UL) ? 1U : 0U;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    if (dual_bank) {
        erase.Banks = FLASH_BANK_2;
        erase.Page = (slot == 0U) ? 124UL : 126UL;
        erase.NbPages = 2UL;
    } else {
        erase.Banks = FLASH_BANK_1;
        erase.Page = (slot == 0U) ? 126UL : 127UL;
        erase.NbPages = 1UL;
    }

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        return 0U;
    }
    return 1U;
}

void FlashParams_LoadOnBoot(void)
{
    FlashParamsRecord rec_a;
    FlashParamsRecord rec_b;
    memcpy(&rec_a, (const void *)FLASH_PARAMS_SLOT_A_ADDR, sizeof(rec_a));
    memcpy(&rec_b, (const void *)FLASH_PARAMS_SLOT_B_ADDR, sizeof(rec_b));

    const uint8_t ok_a = record_is_valid(&rec_a);
    const uint8_t ok_b = record_is_valid(&rec_b);

    if (ok_a && (!ok_b || rec_a.sequence >= rec_b.sequence)) {
        apply_record_to_runtime(&rec_a);
        s_flash_valid = 1U;
        s_flash_sequence = rec_a.sequence;
        s_active_slot = 0U;
    } else if (ok_b) {
        apply_record_to_runtime(&rec_b);
        s_flash_valid = 1U;
        s_flash_sequence = rec_b.sequence;
        s_active_slot = 1U;
    } else {
        s_flash_valid = 0U;
        s_flash_sequence = 0U;
        s_active_slot = 0U;
    }
}

uint8_t FlashParams_SaveCurrent(void)
{
    if (FOC_GetPowerState(LOCAL_AXIS) != 0U) {
        return 0U;
    }

    const uint8_t target_slot = s_flash_valid ? (uint8_t)(s_active_slot ^ 1U) : 0U;
    const uint32_t target_addr = (target_slot == 0U) ? FLASH_PARAMS_SLOT_A_ADDR : FLASH_PARAMS_SLOT_B_ADDR;
    const uint32_t next_seq = s_flash_sequence + 1UL;

    FlashParamsRecord rec;
    capture_runtime_to_record(&rec, next_seq);

    RuntimeWatchdog_Service(1U);
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR | FLASH_FLAG_ALL_ERRORS);

    uint8_t ok = erase_slot(target_slot);
    if (ok) {
        const uint64_t *words = (const uint64_t *)&rec;
        const size_t count = sizeof(rec) / sizeof(uint64_t);
        for (size_t i = 0; i < count; ++i) {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                  target_addr + (uint32_t)(i * 8U),
                                  words[i]) != HAL_OK) {
                ok = 0U;
                break;
            }
        }
    }
    HAL_FLASH_Lock();
    RuntimeWatchdog_Service(1U);

    if (!ok) {
        return 0U;
    }

    FlashParamsRecord verify;
    memcpy(&verify, (const void *)target_addr, sizeof(verify));
    if (!record_is_valid(&verify) || verify.sequence != next_seq) {
        return 0U;
    }

    s_flash_valid = 1U;
    s_flash_sequence = next_seq;
    s_active_slot = target_slot;
    return 1U;
}

uint8_t FlashParams_ResetDefaults(void)
{
    if (FOC_GetPowerState(LOCAL_AXIS) != 0U) {
        return 0U;
    }

    RuntimeWatchdog_Service(1U);
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR | FLASH_FLAG_ALL_ERRORS);
    const uint8_t ok_a = erase_slot(0U);
    const uint8_t ok_b = erase_slot(1U);
    HAL_FLASH_Lock();
    RuntimeWatchdog_Service(1U);

    if (!ok_a || !ok_b) {
        return 0U;
    }

    s_flash_valid = 0U;
    s_flash_sequence = 0U;
    s_active_slot = 0U;

    const float default_off = (LOCAL_AXIS == FOC_AXIS_FY)
                                  ? MOTOR_ELECTRICAL_OFFSET_DEG_FY_DEFAULT
                                  : MOTOR_ELECTRICAL_OFFSET_DEG_SP_DEFAULT;
    (void)FOC_SetElectricalOffset(LOCAL_AXIS, default_off);
    if (LOCAL_AXIS == FOC_AXIS_FY) {
        (void)FOC_SetFySoftLimits(FY_SOFT_LIMIT_MIN_DEG_DEFAULT, FY_SOFT_LIMIT_MAX_DEG_DEFAULT);
    }
    return 1U;
}

uint8_t FlashParams_IsValid(void)
{
    return s_flash_valid;
}

uint32_t FlashParams_GetSequence(void)
{
    return s_flash_sequence;
}
