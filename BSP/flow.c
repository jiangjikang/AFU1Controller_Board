//
// Created by Jack on 2026/6/17.
//

#include "flow.h"

#include "ads8688.h"
#include "dac.h"
#include "filter.h"
#include "pid.h"
#include "stm32h7xx_hal_dac.h"

#define FLOW_DAC_HW_MAX_MV       3300.0f
#define FLOW_MS300_FULL_MV       10000.0f
#define FLOW_DAC_TO_MS300_GAIN   3.142857f
#define FLOW_DAC_CMD_MAX_MV      (FLOW_MS300_FULL_MV / FLOW_DAC_TO_MS300_GAIN)
#define FLOW_MOTOR_FULL_HZ       60.0f
#define FLOW_SENSOR_RES_OHM      499.0f
#define FLOW_SENSOR_ZERO_MA      4.0f
#define FLOW_SENSOR_FULL_MA      20.0f
#define FLOW_SENSOR_ZERO_MV      (FLOW_SENSOR_ZERO_MA * FLOW_SENSOR_RES_OHM)
#define FLOW_SENSOR_FULL_MV      (FLOW_SENSOR_FULL_MA * FLOW_SENSOR_RES_OHM)
#define FLOW_TARGET_HIGH_OFFSET  2.0f
#define FLOW_PID_TRIM_LIMIT_MV   900.0f
#define FLOW_PID_KP              4.0f
#define FLOW_PID_KI              1.5f
#define FLOW_PID_KD              0.0f
#define FLOW_FILTER_LEN          10U

typedef struct
{
    PID_TypeDef pid;
    struct median_filter filter;
    float target_flow;
    float control_target_flow;
    float feedback_flow;
    float feedforward_mv;
    float pid_trim_mv;
    float output_mv;
    float output_hz;
    uint32_t dac_channel;
    uint16_t adc_cmd;
    uint16_t raw_adc;
    uint16_t filt_adc;
} FlowController_t;

static FlowController_t flow_ctrl[FLOW_CH_NUM] = {
    {
        .dac_channel = DAC_CHANNEL_1,
        .adc_cmd = MAN_CH_0,
    },
    {
        .dac_channel = DAC_CHANNEL_2,
        .adc_cmd = MAN_CH_1,
    },
};

static float Flow_Clamp(float value, float upper, float lower)
{
    if (value > upper)
    {
        return upper;
    }

    if (value < lower)
    {
        return lower;
    }

    return value;
}

static uint16_t Flow_MvToDacValue(float mv)
{
    mv = Flow_Clamp(mv, FLOW_DAC_HW_MAX_MV, 0.0f);
    return (uint16_t)(mv + 0.5f);
}

static uint8_t Flow_IsValidChannel(FlowChannel_t ch)
{
    return (ch < FLOW_CH_NUM);
}

void DAC1_Set_Channel_Vol(uint32_t channel, uint16_t vo1)
{
    float temp;

    if (vo1 > 3300U)
    {
        vo1 = 3300U;
    }

    temp = (float)vo1;
    temp = temp * 4095.0f / 3300.0f;

    HAL_DAC_SetValue(&hdac1, channel, DAC_ALIGN_12B_R, (uint32_t)temp);
}

void DAC1_Set_Vol(uint16_t vo1)
{
    DAC1_Set_Channel_Vol(DAC_CHANNEL_1, vo1);
}

uint8_t Flow_SetTarget(FlowChannel_t ch, uint16_t flow)
{
    if (!Flow_IsValidChannel(ch))
    {
        return 0;
    }

    float target = Flow_Clamp((float)flow, MAX_FLOW, 0.0f);
    float control_target = target;

    if (target > 0.0f)
    {
        control_target += FLOW_TARGET_HIGH_OFFSET;
        control_target = Flow_Clamp(control_target, MAX_FLOW, 0.0f);
    }

    flow_ctrl[ch].target_flow = target;
    flow_ctrl[ch].control_target_flow = control_target;
    PID_ChangeSP(&flow_ctrl[ch].pid, control_target);
    PID_Reset(&flow_ctrl[ch].pid);
    flow_ctrl[ch].feedforward_mv = control_target * FLOW_DAC_CMD_MAX_MV / MAX_FLOW;
    flow_ctrl[ch].pid_trim_mv = 0.0f;

    if (target <= 0.0f)
    {
        flow_ctrl[ch].output_mv = 0.0f;
        flow_ctrl[ch].output_hz = 0.0f;
        DAC1_Set_Channel_Vol(flow_ctrl[ch].dac_channel, 0);
    }

    return 1;
}

void Flow_SetAllTargets(uint16_t flow)
{
    for (FlowChannel_t ch = FLOW_CH_1; ch < FLOW_CH_NUM; ch++)
    {
        (void)Flow_SetTarget(ch, flow);
    }
}

void set_flow(uint16_t flow)
{
    Flow_SetAllTargets(flow);
}

void App_Moter_Init(void)
{
    for (FlowChannel_t ch = FLOW_CH_1; ch < FLOW_CH_NUM; ch++)
    {
        PID_Init(&flow_ctrl[ch].pid, FLOW_PID_KP, FLOW_PID_KI, FLOW_PID_KD);
        PID_LimitConfig(&flow_ctrl[ch].pid, FLOW_PID_TRIM_LIMIT_MV, -FLOW_PID_TRIM_LIMIT_MV);
        median_filter_init(&flow_ctrl[ch].filter, FLOW_FILTER_LEN);
        (void)Flow_SetTarget(ch, 0);
    }
}

float Flow_FeedbackMvToFlow(float volt_mV)
{
    float flow = (volt_mV - FLOW_SENSOR_ZERO_MV) * MAX_FLOW /
                 (FLOW_SENSOR_FULL_MV - FLOW_SENSOR_ZERO_MV);

    return Flow_Clamp(flow, MAX_FLOW, 0.0f);
}

void Flow_ControlUpdateAll(void)
{
    for (FlowChannel_t ch = FLOW_CH_1; ch < FLOW_CH_NUM; ch++)
    {
        uint16_t raw_adc = 0;
        Get_MAN_CH_Data(flow_ctrl[ch].adc_cmd, &raw_adc);

        flow_ctrl[ch].raw_adc = raw_adc;
        flow_ctrl[ch].filt_adc = (uint16_t)median_filter(&flow_ctrl[ch].filter, raw_adc);

        float volt_mV = (float)flow_ctrl[ch].filt_adc * 10240.0f / 65536.0f;
        flow_ctrl[ch].feedback_flow = Flow_FeedbackMvToFlow(volt_mV);

        if (flow_ctrl[ch].target_flow <= 0.0f)
        {
            flow_ctrl[ch].output_mv = 0.0f;
            flow_ctrl[ch].pid_trim_mv = 0.0f;
            flow_ctrl[ch].output_hz = 0.0f;
        }
        else
        {
            flow_ctrl[ch].feedforward_mv = flow_ctrl[ch].control_target_flow *
                                           FLOW_DAC_CMD_MAX_MV / MAX_FLOW;
            flow_ctrl[ch].pid_trim_mv = PID_Compute(&flow_ctrl[ch].pid,
                                                    flow_ctrl[ch].feedback_flow);
            flow_ctrl[ch].output_mv = flow_ctrl[ch].feedforward_mv +
                                      flow_ctrl[ch].pid_trim_mv;
            flow_ctrl[ch].output_mv = Flow_Clamp(flow_ctrl[ch].output_mv,
                                                 FLOW_DAC_CMD_MAX_MV,
                                                 0.0f);
            flow_ctrl[ch].output_hz = flow_ctrl[ch].output_mv *
                                      FLOW_DAC_TO_MS300_GAIN *
                                      FLOW_MOTOR_FULL_HZ /
                                      FLOW_MS300_FULL_MV;
        }

        DAC1_Set_Channel_Vol(flow_ctrl[ch].dac_channel,
                             Flow_MvToDacValue(flow_ctrl[ch].output_mv));
    }
}

float Flow_GetTarget(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].target_flow : 0.0f;
}

float Flow_GetControlTarget(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].control_target_flow : 0.0f;
}

float Flow_GetFeedback(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].feedback_flow : 0.0f;
}

float Flow_GetOutputMv(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].output_mv : 0.0f;
}

float Flow_GetOutputHz(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].output_hz : 0.0f;
}
