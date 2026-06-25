//
// Created by Jack on 2026/6/23.
//

#include "dwt.h"
#include "stm32h7xx_hal.h"


void DWT_Init(void)
{
    /* 使能DWT */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* 清零计数器 */
    DWT->CYCCNT = 0;

    /* 启动周期计数器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


uint64_t DWT_GetUs(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}
