#ifndef FLASH_PARAMS_H
#define FLASH_PARAMS_H

#include <stdint.h>

void FlashParams_LoadOnBoot(void);
uint8_t FlashParams_SaveCurrent(void);
uint8_t FlashParams_ResetDefaults(void);
uint8_t FlashParams_IsValid(void);
uint32_t FlashParams_GetSequence(void);

#endif /* FLASH_PARAMS_H */
