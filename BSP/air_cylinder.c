//
// Created by Jack on 2026/6/12.
//

#include "air_cylinder.h"

Cylinder_t current_cylinder = CYL_NONE;
uint8_t current_cylinder_mask = 0U;

static uint8_t Cylinder_ToMask(Cylinder_t cyl)
{
    if ((cyl < CYL_1) || (cyl > CYL_7))
    {
        return 0U;
    }

    return (uint8_t)(1U << ((uint8_t)cyl - 1U));
}

static void Cylinder_WritePin(Cylinder_t cyl, GPIO_PinState state)
{
    switch(cyl)
    {
        case CYL_1:
            HAL_GPIO_WritePin(CYL1_GPIO_Port, CYL1_Pin, state);
            break;

        case CYL_2:
            HAL_GPIO_WritePin(CYL2_GPIO_Port, CYL2_Pin, state);
            break;

        case CYL_3:
            HAL_GPIO_WritePin(CYL3_GPIO_Port, CYL3_Pin, state);
            break;

        case CYL_4:
            HAL_GPIO_WritePin(CYL4_GPIO_Port, CYL4_Pin, state);
            break;

        case CYL_5:
            HAL_GPIO_WritePin(CYL5_GPIO_Port, CYL5_Pin, state);
            break;

        case CYL_6:
            HAL_GPIO_WritePin(CYL6_GPIO_Port, CYL6_Pin, state);
            break;

        case CYL_7:
            HAL_GPIO_WritePin(CYL7_GPIO_Port, CYL7_Pin, state);
            break;

        default:
            break;
    }
}

static void Cylinder_UpdateCurrent(void)
{
    current_cylinder = CYL_NONE;

    for (Cylinder_t cyl = CYL_1; cyl <= CYL_7; cyl++)
    {
        if ((current_cylinder_mask & Cylinder_ToMask(cyl)) != 0U)
        {
            current_cylinder = cyl;
            break;
        }
    }
}

void Cylinder_CloseAll(void)
{
    for (Cylinder_t cyl = CYL_1; cyl <= CYL_7; cyl++)
    {
        Cylinder_WritePin(cyl, GPIO_PIN_RESET);
    }

    current_cylinder_mask = 0U;
    current_cylinder = CYL_NONE;
}

void Cylinder_Open(Cylinder_t cyl)
{
    Cylinder_Set(cyl, 1U);
}

void Cylinder_Close(Cylinder_t cyl)
{
    Cylinder_Set(cyl, 0U);
}

void Cylinder_Set(Cylinder_t cyl, uint8_t enable)
{
    uint8_t mask = Cylinder_ToMask(cyl);

    if (mask == 0U)
    {
        return;
    }

    if (enable != 0U)
    {
        current_cylinder_mask |= mask;
        Cylinder_WritePin(cyl, GPIO_PIN_SET);
    }
    else
    {
        current_cylinder_mask &= (uint8_t)~mask;
        Cylinder_WritePin(cyl, GPIO_PIN_RESET);
    }

    Cylinder_UpdateCurrent();
}

void Cylinder_SetMask(uint8_t mask)
{
    current_cylinder_mask = mask & 0x7FU;

    for (Cylinder_t cyl = CYL_1; cyl <= CYL_7; cyl++)
    {
        GPIO_PinState state = ((current_cylinder_mask & Cylinder_ToMask(cyl)) != 0U) ?
                              GPIO_PIN_SET :
                              GPIO_PIN_RESET;
        Cylinder_WritePin(cyl, state);
    }

    Cylinder_UpdateCurrent();
}

uint8_t Cylinder_GetMask(void)
{
    return current_cylinder_mask;
}
