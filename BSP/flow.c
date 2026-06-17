//
// Created by Jack on 2026/6/17.
//

#include "flow.h"
#include "dac.h"
#include "cmd.h"
#include "stm32h7xx_hal_dac.h"




void set_flow(uint8_t flow)
{
    uint16_t dac_mv;

    dac_mv = (uint16_t)(flow * 10000.0f / MAX_FLOW / 3.142857f);

    DAC1_Set_Vol(dac_mv);
}





// Set DAC channel 1 output voltage.
// vo2: 0~3300 means 0~3.3V.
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
















