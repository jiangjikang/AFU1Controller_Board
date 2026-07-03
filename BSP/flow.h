//
// Created by Jack on 2026/6/17.
//

#ifndef AFU1_CAIL_BOARD_FLOW_H
#define AFU1_CAIL_BOARD_FLOW_H

#include <stdint.h>

#define FLOW_CH_1_MAX_FLOW       300.0f
#define FLOW_CH_2_MAX_FLOW       53.0f
#define MAX_FLOW                 FLOW_CH_1_MAX_FLOW
#define FLOW_CONTROL_PERIOD_MS   100U

typedef enum
{
    FLOW_CH_1 = 0,
    FLOW_CH_2,
    FLOW_CH_NUM
} FlowChannel_t;

void DAC1_Set_Vol(uint16_t vo1);
void DAC1_Set_Channel_Vol(uint32_t channel, uint16_t vo1);

void set_flow(uint16_t flow);
uint8_t Flow_SetTarget(FlowChannel_t ch, uint16_t flow);
void Flow_SetAllTargets(uint16_t flow);
void App_Moter_Init(void);
void Flow_ControlUpdateAll(void);
float Flow_FeedbackMvToFlow(FlowChannel_t ch, float volt_mV);
float Flow_GetTarget(FlowChannel_t ch);
float Flow_GetControlTarget(FlowChannel_t ch);
float Flow_GetMaxFlow(FlowChannel_t ch);
float Flow_GetFeedback(FlowChannel_t ch);
float Flow_GetFeedbackMv(FlowChannel_t ch);
float Flow_GetFeedbackMa(FlowChannel_t ch);
uint16_t Flow_GetRawAdc(FlowChannel_t ch);
uint16_t Flow_GetFiltAdc(FlowChannel_t ch);
float Flow_GetOutputMv(FlowChannel_t ch);
float Flow_GetOutputHz(FlowChannel_t ch);

#endif // AFU1_CAIL_BOARD_FLOW_H
