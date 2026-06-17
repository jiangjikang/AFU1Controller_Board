//
// Created by Jack on 2026/6/12.
//

#include "air_cylinder.h"

#include <string.h>

#include "usart.h"

Cylinder_t current_cylinder = CYL_NONE;

void Cylinder_CloseAll(void)
{
    HAL_GPIO_WritePin(CYL1_GPIO_Port, CYL1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL2_GPIO_Port, CYL2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL3_GPIO_Port, CYL3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL4_GPIO_Port, CYL4_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL5_GPIO_Port, CYL5_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL6_GPIO_Port, CYL6_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYL7_GPIO_Port, CYL7_Pin, GPIO_PIN_RESET);

    current_cylinder = CYL_NONE;
}

void Cylinder_Open(Cylinder_t cyl)
{
    /* 先关闭所有气缸 */
    Cylinder_CloseAll();

    switch(cyl)
    {
        case CYL_1:
            HAL_GPIO_WritePin(CYL1_GPIO_Port, CYL1_Pin, GPIO_PIN_SET);
            break;

        case CYL_2:
            HAL_GPIO_WritePin(CYL2_GPIO_Port, CYL2_Pin, GPIO_PIN_SET);
            break;

        case CYL_3:
            HAL_GPIO_WritePin(CYL3_GPIO_Port, CYL3_Pin, GPIO_PIN_SET);
            break;

        case CYL_4:
            HAL_GPIO_WritePin(CYL4_GPIO_Port, CYL4_Pin, GPIO_PIN_SET);
            break;

        case CYL_5:
            HAL_GPIO_WritePin(CYL5_GPIO_Port, CYL5_Pin, GPIO_PIN_SET);
            break;

        case CYL_6:
            HAL_GPIO_WritePin(CYL6_GPIO_Port, CYL6_Pin, GPIO_PIN_SET);
            break;

        case CYL_7:
            HAL_GPIO_WritePin(CYL7_GPIO_Port, CYL7_Pin, GPIO_PIN_SET);
            break;

        default:
            break;
    }

    current_cylinder = cyl;
}


void ProcessUartCommand(uint8_t *cmd, uint16_t len)
{
    Cylinder_t cyl = CYL_NONE;

    if (len >= 200)
    {
        len = 199;
    }
    cmd[len] = '\0';

    if (ParseSetCylinderCommand(cmd, &cyl) != 0)
    {
        char ok_msg[] = "OK: cyl 1\r\n";

        if (cyl == CYL_NONE)
        {
            Cylinder_CloseAll();
        }
        else
        {
            Cylinder_Open(cyl);
        }
        ok_msg[8] = (char)('0' + (uint8_t)cyl);
        UartSendString(ok_msg);
    }
    else
    {
        UartSendString("ERR: use set cyl 0-7\r\n");
    }
}

static uint8_t ParseSetCylinderCommand(const uint8_t *cmd, Cylinder_t *cyl)
{
    const uint8_t set_kw[] = "set";
    const uint8_t cyl_kw[] = "cyl";
    uint8_t i = 0;

    while (IsCommandSpace(*cmd))
    {
        cmd++;
    }

    for (i = 0; i < sizeof(set_kw) - 1; i++)
    {
        if (cmd[i] != set_kw[i])
        {
            return 0;
        }
    }
    cmd += sizeof(set_kw) - 1;

    if (!IsCommandSpace(*cmd))
    {
        return 0;
    }
    while (IsCommandSpace(*cmd))
    {
        cmd++;
    }

    for (i = 0; i < sizeof(cyl_kw) - 1; i++)
    {
        if (cmd[i] != cyl_kw[i])
        {
            return 0;
        }
    }
    cmd += sizeof(cyl_kw) - 1;

    if (!IsCommandSpace(*cmd))
    {
        return 0;
    }
    while (IsCommandSpace(*cmd))
    {
        cmd++;
    }

    if ((*cmd < '0') || (*cmd > '7'))
    {
        return 0;
    }

    *cyl = (Cylinder_t)(*cmd - '0');
    cmd++;

    while (IsCommandSpace(*cmd))
    {
        cmd++;
    }

    return (*cmd == '\0') ? 1 : 0;
}

static uint8_t IsCommandSpace(uint8_t ch)
{
    return (ch == ' ') || (ch == '\t');
}



static void UartSendString(const char *str)
{
    HAL_UART_Transmit(&huart1, (const uint8_t *)str, (uint16_t)strlen(str), 1000);
}








