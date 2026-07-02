//
// Created by Jack on 2026/6/23.
//

#include "dwt.h"
#include "stm32h7xx_hal.h"

static uint32_t last_cycle_count = 0;
static uint64_t cycle_count_high = 0;

void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;
    last_cycle_count = 0;
    cycle_count_high = 0;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint64_t DWT_GetUs(void)
{
    uint32_t cycle_count = DWT->CYCCNT;

    if (cycle_count < last_cycle_count)
    {
        cycle_count_high += 0x100000000ULL;
    }

    last_cycle_count = cycle_count;

    return (cycle_count_high + cycle_count) / (SystemCoreClock / 1000000U);
}
