//
// Created by Jack on 2026/6/17.
//
#include "cmd.h"
#include <string.h>
#include "air_cylinder.h"
#include "flow.h"
#include "stm32h7xx_hal_uart.h"
#include "usart.h"
#include <stdio.h>

#define FLOW_COMMAND_SCALE 10U

static uint8_t ParseFlowTenths(const char *token, uint16_t *value_x10)
{
    uint32_t whole = 0U;
    uint32_t fraction = 0U;
    const char *p = token;

    if ((p == NULL) || (*p < '0') || (*p > '9'))
    {
        return 0;
    }

    while ((*p >= '0') && (*p <= '9'))
    {
        whole = whole * 10U + (uint32_t)(*p - '0');
        if (whole > (UINT16_MAX / FLOW_COMMAND_SCALE))
        {
            return 0;
        }
        p++;
    }

    if (*p == '.')
    {
        p++;
        if ((*p < '0') || (*p > '9'))
        {
            return 0;
        }

        fraction = (uint32_t)(*p - '0');
        p++;
    }

    if (*p != '\0')
    {
        return 0;
    }

    *value_x10 = (uint16_t)(whole * FLOW_COMMAND_SCALE + fraction);
    return 1;
}

void UartSendString(const char *str)
{
    HAL_UART_Transmit(&huart1, (const uint8_t *)str, (uint16_t)strlen(str), 50);
}

uint8_t IsCommandSpace(uint8_t ch)
{
    return (ch == ' ') || (ch == '\t');
}



uint8_t ParseCommand(const char *str, Command_t *cmd)
{

    char action[16];
    char object[16];
    char arg1[16];
    char arg2[16];
    int value;
    int channel;
    int fields;

    cmd->type = CMD_UNKNOWN;
    cmd->channel = 0;
    cmd->value = 0;

    fields = sscanf(str, "%15s %15s %15s %15s", action, object, arg1, arg2);
    if(fields < 3)    return 0;

    if(strcmp(action, "set") != 0)  return 0;

    if(strcmp(object, "cyl") == 0)
    {
        cmd->type = CMD_SET_CYL;

        if(fields == 3)
        {
            if(sscanf(arg1, "%d", &value) != 1)    return 0;
            cmd->channel = 0;
            cmd->value = (uint16_t)value;
            return 1;
        }

        if(strcmp(arg1, "all") == 0)
        {
            if(sscanf(arg2, "%d", &value) != 1)    return 0;
            cmd->channel = 0xFFU;
            cmd->value = (uint16_t)value;
            return 1;
        }

        if((sscanf(arg1, "%d", &channel) != 1) ||
           (channel < 1) ||
           (channel > 7))
        {
            return 0;
        }

        if(sscanf(arg2, "%d", &value) != 1)    return 0;
        cmd->channel = (uint8_t)channel;
        cmd->value = value;
        return 1;
    }

    if(strcmp(object, "flow") == 0)
    {
        cmd->type = CMD_SET_FLOW;

        if(fields == 3)
        {
            cmd->channel = 0;
            if(!ParseFlowTenths(arg1, &cmd->value))
            {
                return 0;
            }
        }
        else if(strcmp(arg1, "all") == 0)
        {
            cmd->channel = 0;
            if(!ParseFlowTenths(arg2, &cmd->value))
            {
                return 0;
            }
        }
        else if((sscanf(arg1, "%d", &channel) == 1) &&
                (channel >= 1) &&
                (channel <= FLOW_CH_NUM))
        {
            cmd->channel = (uint8_t)channel;
            if(!ParseFlowTenths(arg2, &cmd->value))
            {
                return 0;
            }
        }
        else
        {
            return 0;
        }

        return 1;
    }

    return 0;
}

void ProcessUartCommand(uint8_t *rx_buf, uint16_t len)
{
    Command_t cmd;

    if(len >= 200)
    {
        len = 199;
    }

    rx_buf[len] = '\0';

    if(!ParseCommand((char *)rx_buf, &cmd))
    {
        UartSendString("ERR\r\n");
        return;
    }

    switch(cmd.type)
    {
    case CMD_SET_CYL:

        if(cmd.channel == 0U)
        {
            if(cmd.value > 7)
            {
                UartSendString("ERR: cyl 0~7\r\n");
                return;
            }

            if(cmd.value == 0)
            {
                Cylinder_CloseAll();
            }
            else
            {
                Cylinder_Open((Cylinder_t)cmd.value);
            }
        }
        else if(cmd.channel == 0xFFU)
        {
            if(cmd.value == 0)
            {
                Cylinder_CloseAll();
            }
            else
            {
                Cylinder_SetMask(0x7FU);
            }
        }
        else
        {
            if(cmd.value > 1)
            {
                UartSendString("ERR: cyl state 0/1\r\n");
                return;
            }

            Cylinder_Set((Cylinder_t)cmd.channel, (uint8_t)cmd.value);
        }

        UartSendString("OK\r\n");
        break;

    case CMD_SET_FLOW:

        float flow = (float)cmd.value / (float)FLOW_COMMAND_SCALE;

        if(cmd.channel == 0)
        {
            if((flow > Flow_GetMaxFlow(FLOW_CH_1)) ||
               (flow > Flow_GetMaxFlow(FLOW_CH_2)))
            {
                UartSendString("ERR: flow all range\r\n");
                return;
            }

            Flow_SetAllTargets(flow);
        }
        else
        {
            FlowChannel_t flow_ch = (FlowChannel_t)(cmd.channel - 1U);

            if(flow > Flow_GetMaxFlow(flow_ch))
            {
                UartSendString("ERR: flow range\r\n");
                return;
            }

            if(!Flow_SetTarget(flow_ch, flow))
            {
                UartSendString("ERR: flow ch 1~2\r\n");
                return;
            }
        }

        UartSendString("OK\r\n");
        break;

    default:
        UartSendString("ERR\r\n");
        break;
    }
}
