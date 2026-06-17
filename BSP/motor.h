//
// Created by Jack on 2026/6/13.
//

#ifndef AFU1_CAIL_BOARD_MOTOR_H
#define AFU1_CAIL_BOARD_MOTOR_H

#define MOTOR_MAX_SPEED 2890
#include <stdint.h>

void DAC1_Set_Vo1(uint16_t vo1);
void inverter_set_freq(float freq_hz);

#endif //AFU1_CAIL_BOARD_MOTOR_H