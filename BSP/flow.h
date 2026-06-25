//
// Created by Jack on 2026/6/17.
//

#ifndef AFU1_CAIL_BOARD_FLOW_H
#define AFU1_CAIL_BOARD_FLOW_H
#include <stdint.h>

#define MAX_FLOW        250

void DAC1_Set_Vol(uint16_t vo1);
void set_flow(uint16_t flow);
void App_Moter_Init(void);

#endif //AFU1_CAIL_BOARD_FLOW_H