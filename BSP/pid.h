//
// Created by Jack on 2026/6/15.
//

#ifndef AFU1_CAIL_BOARD_PID_H
#define AFU1_CAIL_BOARD_PID_H
#include <stdint.h>

typedef struct
{
    float Kp;   //比例项系数
    float Ki;   //积分项系数
    float Kd;   //微分项系数
    float Sp;   //输入项系数

    uint64_t last_T;    // 上一次PID运行的时间
    float last_E;       // 上一次PID运行产生的误差
    float last_I;       // 上一次PID运行产生的积分值

} PID_TypeDef;

void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd);
void PID_ChangeSP(PID_TypeDef *PID, float SP);
float PID_Compute(PID_TypeDef *PID, float FB);

#endif //AFU1_CAIL_BOARD_PID_H