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
    int value;
    int channel;
    int fields;

    cmd->type = CMD_UNKNOWN;
    cmd->channel = 0;
    cmd->value = 0;

    fields = sscanf(str, "%15s %15s %15s %d", action, object, arg1, &value);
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
            if(sscanf(arg1, "%d", &value) != 1)
            {
                return 0;
            }
        }
        else if(strcmp(arg1, "all") == 0)
        {
            cmd->channel = 0;
        }
        else if((sscanf(arg1, "%d", &channel) == 1) &&
                (channel >= 1) &&
                (channel <= FLOW_CH_NUM))
        {
            cmd->channel = (uint8_t)channel;
        }
        else
        {
            return 0;
        }

        cmd->value = (uint16_t)value;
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

        if(cmd.channel == 0)
        {
            if((cmd.value > Flow_GetMaxFlow(FLOW_CH_1)) ||
               (cmd.value > Flow_GetMaxFlow(FLOW_CH_2)))
            {
                UartSendString("ERR: flow all range\r\n");
                return;
            }

            Flow_SetAllTargets(cmd.value);
        }
        else
        {
            FlowChannel_t flow_ch = (FlowChannel_t)(cmd.channel - 1U);

            if(cmd.value > Flow_GetMaxFlow(flow_ch))
            {
                UartSendString("ERR: flow range\r\n");
                return;
            }

            if(!Flow_SetTarget(flow_ch, cmd.value))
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
