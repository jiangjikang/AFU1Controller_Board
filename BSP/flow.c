//
// Created by Jack on 2026/6/17.
//

#include "flow.h"
#include "dac.h"
#include "cmd.h"
#include "stm32h7xx_hal_dac.h"
#include "pid.h"


static PID_TypeDef PID_Flow;

void set_flow(uint16_t flow)
{
    uint16_t dac_mv;

    dac_mv = (uint16_t)(flow * 10000.0f / MAX_FLOW / 3.142857f);

    DAC1_Set_Vol(dac_mv);
}


/**
 * @brief 设置DAC1通道1输出电压
 * @param vo1 DAC输出电压，单位：mV（0~3300）
 * @note DAC参考电压为3.3V
 */
void DAC1_Set_Vol(uint16_t vo1)
{
    float temp;

    temp = (float)vo1;
    temp = temp * 4095.0f / 3300.0f;

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)temp);
}



void App_Moter_Init(void)
{
    PID_Init(&PID_Flow, 0.5, 7, 0);
    PID_LimitConfig(&PID_Flow, 0, 10.5);
}
















