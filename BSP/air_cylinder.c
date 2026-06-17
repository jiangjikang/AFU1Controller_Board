//
// Created by Jack on 2026/6/12.
//

#include "air_cylinder.h"
#include <string.h>
#include "cmd.h"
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











