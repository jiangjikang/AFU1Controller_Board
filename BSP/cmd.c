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
    HAL_UART_Transmit(&huart1, (const uint8_t *)str, (uint16_t)strlen(str), 1000);
}

uint8_t IsCommandSpace(uint8_t ch)
{
    return (ch == ' ') || (ch == '\t');
}



uint8_t ParseCommand(const char *str, Command_t *cmd)
{

    char action[16];
    char object[16];
    int value;

    if(sscanf(str, "%15s %15s %d", action, object, &value) != 3)    return 0;

    if(strcmp(action, "set") != 0)  return 0;

    if(strcmp(object, "cyl") == 0)
    {
        cmd->type = CMD_SET_CYL;
        cmd->value = value;
        return 1;
    }

    if(strcmp(object, "flow") == 0)
    {
        cmd->type = CMD_SET_FLOW;
        cmd->value = value;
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

        UartSendString("OK\r\n");
        break;

    case CMD_SET_FLOW:

        if(cmd.value > MAX_FLOW)
        {
            UartSendString("ERR: flow range\r\n");
            return;
        }

        set_flow(cmd.value);

        UartSendString("OK\r\n");
        break;

    default:
        UartSendString("ERR\r\n");
        break;
    }
}
