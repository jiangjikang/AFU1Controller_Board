//
// Created by Jack on 2026/6/17.
//

#include "flow.h"

#include "ads8688.h"
#include "air_cylinder.h"
#include "dac.h"
#include "filter.h"
#include "pid.h"
#include "stm32h7xx_hal_dac.h"

#define FLOW_DAC_HW_MAX_MV       3300.0f
#define FLOW_MS300_FULL_MV       10000.0f

#define FLOW_DAC_TO_MS300_GAIN   3.142857f
#define FLOW_DAC_CMD_MAX_MV      (FLOW_MS300_FULL_MV / FLOW_DAC_TO_MS300_GAIN)
#define FLOW_MOTOR_FULL_HZ       60.0f
#define FLOW_LOW_FLOW_LIMIT       8.0f
#define FLOW_LOW_FLOW_BOOST_HZ    10.0f
#define FLOW_LOW_FLOW_BOOST_MV    (FLOW_DAC_CMD_MAX_MV * FLOW_LOW_FLOW_BOOST_HZ / FLOW_MOTOR_FULL_HZ)
#define FLOW_LOW_FLOW_BOOST_TIME_MS 3000U
#define FLOW_LOW_FLOW_BOOST_CYCLES (FLOW_LOW_FLOW_BOOST_TIME_MS / FLOW_CONTROL_PERIOD_MS)
#define FLOW_LOW_FLOW_BOOST_EXIT_RATIO 0.8f
#define FLOW_SENSOR_ZERO_MA      4.0f
#define FLOW_SENSOR_FULL_MA      20.0f
#define FLOW_CH_1_SENSOR_RES_OHM 499.0f
#define FLOW_CH_2_SENSOR_RES_OHM 499.0f
#define FLOW_CH_1_ZERO_MV        (FLOW_SENSOR_ZERO_MA * FLOW_CH_1_SENSOR_RES_OHM)
#define FLOW_CH_1_FULL_MV        (FLOW_SENSOR_FULL_MA * FLOW_CH_1_SENSOR_RES_OHM)
#define FLOW_CH_2_ZERO_MV        (FLOW_SENSOR_ZERO_MA * FLOW_CH_2_SENSOR_RES_OHM)
#define FLOW_CH_2_FULL_MV        (FLOW_SENSOR_FULL_MA * FLOW_CH_2_SENSOR_RES_OHM)
#define FLOW_PID_TRIM_LIMIT_MV   1800.0f
#define FLOW_PID_KP              20.0f
#define FLOW_PID_KI              5.0f
#define FLOW_PID_KD              10.0f
#define FLOW_FILTER_LEN          10U
#define FLOW_CH_1_ADC_CMD        MAN_CH_0
#define FLOW_CH_2_ADC_CMD        MAN_CH_1
#define FLOW_CH_2_CYL_2_ADC_CMD  MAN_CH_7
#define FLOW_CH_2_CYL_2_MAX_FLOW 21.0f
#define FLOW_ADC_DISCARD_READS   2U
#define FLOW_ADC_AVG_READS       4U

typedef struct
{
    PID_TypeDef pid;
    struct median_filter filter;
    float max_flow;
    float target_flow;
    float control_target_flow;
    float feedback_flow;
    float feedback_mv;
    float feedback_ma;
    float feedforward_mv;
    float pid_trim_mv;
    float output_mv;
    float output_hz;
    uint16_t low_flow_boost_cycles;
    uint8_t low_flow_boost_active;
    uint32_t dac_channel;
    uint16_t adc_cmd;
    float sensor_res_ohm;
    float sensor_zero_mv;
    float sensor_full_mv;
    uint16_t raw_adc;
    uint16_t filt_adc;
} FlowController_t;

static FlowController_t flow_ctrl[FLOW_CH_NUM] = {
    {
        .dac_channel = DAC_CHANNEL_1,
        .adc_cmd = FLOW_CH_1_ADC_CMD,
        .max_flow = FLOW_CH_1_MAX_FLOW,
        .sensor_res_ohm = FLOW_CH_1_SENSOR_RES_OHM,
        .sensor_zero_mv = FLOW_CH_1_ZERO_MV,
        .sensor_full_mv = FLOW_CH_1_FULL_MV,
    },
    {
        .dac_channel = DAC_CHANNEL_2,
        .adc_cmd = FLOW_CH_2_ADC_CMD,
        .max_flow = FLOW_CH_2_MAX_FLOW,
        .sensor_res_ohm = FLOW_CH_2_SENSOR_RES_OHM,
        .sensor_zero_mv = FLOW_CH_2_ZERO_MV,
        .sensor_full_mv = FLOW_CH_2_FULL_MV,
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

/**
 * @brief Reset the samples retained by one flow feedback filter.
 *
 * The buffers are allocated at startup, so only the filter state is reset
 * when its ADC source changes.
 *
 * @param filter Flow feedback filter to reset.
 */
static void Flow_ResetFilter(struct median_filter *filter)
{
    filter->cnt = 0U;
    filter->full_flag = 0U;
    filter->last_value = 0;
}

/**
 * @brief Update the feedback source and range used by flow channel 2.
 *
 * Cylinder 2 selects its dedicated 0 to 21 L/min flow meter on MAN_CH_7.
 * When cylinder 2 is closed, channel 2 uses its normal MAN_CH_1 meter with
 * the 0 to 70 L/min range.
 */
static void Flow_UpdateChannel2Config(void)
{
    FlowController_t *ctrl = &flow_ctrl[FLOW_CH_2];
    uint8_t cylinder_2_open = (Cylinder_GetMask() &
                               (uint8_t)(1U << (CYL_2 - 1U))) != 0U;
    uint16_t adc_cmd = cylinder_2_open ? FLOW_CH_2_CYL_2_ADC_CMD : FLOW_CH_2_ADC_CMD;
    float max_flow = cylinder_2_open ? FLOW_CH_2_CYL_2_MAX_FLOW : FLOW_CH_2_MAX_FLOW;

    if ((ctrl->adc_cmd == adc_cmd) && (ctrl->max_flow == max_flow))
    {
        return;
    }

    ctrl->adc_cmd = adc_cmd;
    ctrl->max_flow = max_flow;
    ctrl->target_flow = Flow_Clamp(ctrl->target_flow, max_flow, 0.0f);
    ctrl->control_target_flow = Flow_Clamp(ctrl->control_target_flow, max_flow, 0.0f);
    PID_ChangeSP(&ctrl->pid, ctrl->control_target_flow);
    PID_Reset(&ctrl->pid);
    Flow_ResetFilter(&ctrl->filter);
}

static uint16_t Flow_ReadAdcStable(uint16_t adc_cmd)
{
    uint16_t adc = 0;
    uint32_t sum = 0;

    for (uint8_t i = 0; i < FLOW_ADC_DISCARD_READS; i++)
    {
        Get_MAN_CH_Data(adc_cmd, &adc);
    }

    for (uint8_t i = 0; i < FLOW_ADC_AVG_READS; i++)
    {
        Get_MAN_CH_Data(adc_cmd, &adc);
        sum += adc;
    }

    return (uint16_t)(sum / FLOW_ADC_AVG_READS);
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

uint8_t Flow_SetTarget(FlowChannel_t ch, float flow)
{
    if (!Flow_IsValidChannel(ch))
    {
        return 0;
    }

    if (ch == FLOW_CH_2)
    {
        Flow_UpdateChannel2Config();
    }

    float target = Flow_Clamp(flow, flow_ctrl[ch].max_flow, 0.0f);
    float control_target = target;

    flow_ctrl[ch].target_flow = target;
    flow_ctrl[ch].control_target_flow = control_target;
    PID_ChangeSP(&flow_ctrl[ch].pid, control_target);
    PID_Reset(&flow_ctrl[ch].pid);
    flow_ctrl[ch].feedforward_mv = control_target * FLOW_DAC_CMD_MAX_MV / flow_ctrl[ch].max_flow;
    flow_ctrl[ch].pid_trim_mv = 0.0f;
    flow_ctrl[ch].low_flow_boost_active = (target > 0.0f) &&
                                           (target <= FLOW_LOW_FLOW_LIMIT);
    flow_ctrl[ch].low_flow_boost_cycles = flow_ctrl[ch].low_flow_boost_active ?
                                           FLOW_LOW_FLOW_BOOST_CYCLES :
                                           0U;

    if (target <= 0.0f)
    {
        flow_ctrl[ch].output_mv = 0.0f;
        flow_ctrl[ch].output_hz = 0.0f;
        DAC1_Set_Channel_Vol(flow_ctrl[ch].dac_channel, 0);
    }

    return 1;
}

void Flow_SetAllTargets(float flow)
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

float Flow_FeedbackMvToFlow(FlowChannel_t ch, float volt_mV)
{
    if (!Flow_IsValidChannel(ch))
    {
        return 0.0f;
    }

    float span_mv = flow_ctrl[ch].sensor_full_mv - flow_ctrl[ch].sensor_zero_mv;
    if (span_mv <= 0.0f)
    {
        return 0.0f;
    }

    float flow = (volt_mV - flow_ctrl[ch].sensor_zero_mv) * flow_ctrl[ch].max_flow / span_mv;

    return Flow_Clamp(flow, flow_ctrl[ch].max_flow, 0.0f);
}

void Flow_ControlUpdateAll(void)
{
    for (FlowChannel_t ch = FLOW_CH_1; ch < FLOW_CH_NUM; ch++)
    {
        if (ch == FLOW_CH_2)
        {
            Flow_UpdateChannel2Config();
        }

        uint16_t raw_adc = Flow_ReadAdcStable(flow_ctrl[ch].adc_cmd);

        flow_ctrl[ch].raw_adc = raw_adc;
        flow_ctrl[ch].filt_adc = (uint16_t)median_filter(&flow_ctrl[ch].filter, raw_adc);

        flow_ctrl[ch].feedback_mv = (float)flow_ctrl[ch].filt_adc * 10240.0f / 65535.0f;
        flow_ctrl[ch].feedback_ma = flow_ctrl[ch].feedback_mv / flow_ctrl[ch].sensor_res_ohm;
        flow_ctrl[ch].feedback_flow = Flow_FeedbackMvToFlow(ch, flow_ctrl[ch].feedback_mv);

        if (flow_ctrl[ch].target_flow <= 0.0f)
        {
            flow_ctrl[ch].output_mv = 0.0f;
            flow_ctrl[ch].pid_trim_mv = 0.0f;
            flow_ctrl[ch].output_hz = 0.0f;
        }
        else
        {
            if (flow_ctrl[ch].low_flow_boost_active != 0U)
            {
                if ((flow_ctrl[ch].feedback_flow >=
                     (flow_ctrl[ch].target_flow * FLOW_LOW_FLOW_BOOST_EXIT_RATIO)) ||
                    (flow_ctrl[ch].low_flow_boost_cycles == 0U))
                {
                    flow_ctrl[ch].low_flow_boost_active = 0U;
                    PID_Reset(&flow_ctrl[ch].pid);
                }
                else
                {
                    flow_ctrl[ch].low_flow_boost_cycles--;
                    flow_ctrl[ch].pid_trim_mv = 0.0f;
                    flow_ctrl[ch].output_mv = FLOW_LOW_FLOW_BOOST_MV;
                    flow_ctrl[ch].output_hz = FLOW_LOW_FLOW_BOOST_HZ;
                }
            }

            if (flow_ctrl[ch].low_flow_boost_active == 0U)
            {
                flow_ctrl[ch].feedforward_mv = flow_ctrl[ch].control_target_flow *
                                               FLOW_DAC_CMD_MAX_MV / flow_ctrl[ch].max_flow;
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

float Flow_GetMaxFlow(FlowChannel_t ch)
{
    if (ch == FLOW_CH_2)
    {
        Flow_UpdateChannel2Config();
    }

    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].max_flow : 0.0f;
}

float Flow_GetFeedback(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].feedback_flow : 0.0f;
}

float Flow_GetFeedbackMv(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].feedback_mv : 0.0f;
}

float Flow_GetFeedbackMa(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].feedback_ma : 0.0f;
}

uint16_t Flow_GetRawAdc(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].raw_adc : 0U;
}

uint16_t Flow_GetFiltAdc(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].filt_adc : 0U;
}

float Flow_GetOutputMv(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].output_mv : 0.0f;
}

float Flow_GetOutputHz(FlowChannel_t ch)
{
    return Flow_IsValidChannel(ch) ? flow_ctrl[ch].output_hz : 0.0f;
}
