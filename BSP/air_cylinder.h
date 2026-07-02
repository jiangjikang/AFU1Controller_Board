//
// Created by Jack on 2026/6/12.
//

#ifndef AFU1_CAIL_BOARD_AIR_CYLINDER_H
#define AFU1_CAIL_BOARD_AIR_CYLINDER_H

#include <stdint.h>
#include "stm32h7xx.h"


/* 气缸端口定义 */
#define CYL1_GPIO_Port GPIOC
#define CYL2_GPIO_Port GPIOC
#define CYL3_GPIO_Port GPIOC
#define CYL4_GPIO_Port GPIOA
#define CYL5_GPIO_Port GPIOE
#define CYL6_GPIO_Port GPIOE
#define CYL7_GPIO_Port GPIOA

/* 气缸引脚定义 */
#define CYL1_Pin GPIO_PIN_3
#define CYL2_Pin GPIO_PIN_2
#define CYL3_Pin GPIO_PIN_0
#define CYL4_Pin GPIO_PIN_3
#define CYL5_Pin GPIO_PIN_12
#define CYL6_Pin GPIO_PIN_10
#define CYL7_Pin GPIO_PIN_6



typedef enum
{
    CYL_NONE = 0,           // 关闭所有气缸
    CYL_1,                  // 开启气缸DN15对应气缸
    CYL_2,                  // 开启气缸DN8对应气缸
    CYL_3,                  // 开启气缸DN25对应气缸
    CYL_4,                  // 开启气缸DN20对应气缸
    CYL_5,                  // 开启气缸DN15对应气缸
    CYL_6,                  // 开启气缸DN10对应气缸
    CYL_7,                  // 开启气缸DN8对应气缸
} Cylinder_t;



extern Cylinder_t current_cylinder;
extern uint8_t current_cylinder_mask;

void Cylinder_CloseAll(void);
void Cylinder_Open(Cylinder_t cyl);
void Cylinder_Close(Cylinder_t cyl);
void Cylinder_Set(Cylinder_t cyl, uint8_t enable);
void Cylinder_SetMask(uint8_t mask);
uint8_t Cylinder_GetMask(void);

void ProcessUartCommand(uint8_t *cmd, uint16_t len);

#endif //AFU1_CAIL_BOARD_AIR_CYLINDER_H
