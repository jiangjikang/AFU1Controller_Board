//
// Created by Jack on 2026/6/13.
//

#include "motor.h"
#include "dac.h"
#include "stm32h7xx_hal_dac.h"

// Set DAC channel 1 output voltage.
// vo2: 0~3300 means 0~3.3V.
/**
 * @brief 设置DAC1通道1输出电压
 * @param vo1 DAC输出电压，单位：mV（0~3300）
 * @note DAC参考电压为3.3V
 */
void DAC1_Set_Vo1(uint16_t vo1)
{
    double temp = vo1;
    temp /= 1000;
    temp = temp * 4096 / 3.3;
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, temp);
}

void inverter_set_freq(float freq_hz)
{
    float vout;
    float vdac;

    vout = freq_hz * 10.0f / 50.0f;
    vdac = vout / 3.1428571428571f;

    DAC1_Set_Vo1((uint16_t)(vdac * 1000));
}



