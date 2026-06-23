//
// Created by Jack on 2026/6/23.
//

#include "core_cm7.h"
#include "dwt.h"

#include "system_stm32h7xx.h"


void DWT_Init(void)
{
    /* 使能DWT */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* 清零计数器 */
    DWT->CYCCNT = 0;

    /* 启动周期计数器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


uint32_t DWT_GetUs(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}
