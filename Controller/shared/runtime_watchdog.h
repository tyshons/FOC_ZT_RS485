#ifndef RUNTIME_WATCHDOG_H
#define RUNTIME_WATCHDOG_H
#include "main.h"

/* STM32F407 and STM32G474 IWDG. Nominal (499+1)*64/32 kHz = 1 s.
 * Allow for LSI variation. Always require advancing SysTick and foreground. */
static volatile uint32_t reset_flags, watchdog_refreshes;
static uint32_t watchdog_tick;

static inline void RuntimeWatchdog_Start(void)
{
    reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = IWDG_PR_PR_2;
    IWDG->RLR = 499U;
    const uint32_t start = HAL_GetTick();
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) {
        if (HAL_GetTick() - start > 20U) Error_Handler();
    }
    IWDG->KR = 0xAAAAU;
    watchdog_tick = HAL_GetTick();
}

static inline void RuntimeWatchdog_Service(uint8_t healthy)
{
    const uint32_t now = HAL_GetTick();
    if (healthy && now - watchdog_tick >= 25U) {
        IWDG->KR = 0xAAAAU;
        watchdog_tick = now;
        ++watchdog_refreshes;
    }
}
#endif
