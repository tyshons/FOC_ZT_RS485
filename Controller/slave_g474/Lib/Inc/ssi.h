//
// 创建于 2026/5/22。
//

#ifndef FOC_ZT_SSI_H
#define FOC_ZT_SSI_H

#include <stdint.h>

typedef struct {
  uint32_t raw_frame, cycles, tick_ms, sequence;
  float angle_deg;
  uint8_t valid;
} EncoderSample;
EncoderSample SSI_Snapshot(void);
void SSI_InitClock(void);
void ssi_process_sp(void);
uint32_t SSI_GetValidSampleCount_sp(void);
uint32_t SSI_GetFrameAgeMs_sp(void);
uint32_t SSI_GetTransferStartErrorCount_sp(void);
uint32_t SSI_GetRejectedSampleCount_sp(void);
uint32_t SSI_GetSpiErrorCount_sp(void);
uint8_t SSI_IsFrameFresh_sp(uint32_t max_age_ms);
void SSI_RearmValidation_sp(void);
void SSI_Background(void);

#endif
