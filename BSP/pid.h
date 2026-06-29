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

    uint64_t Last_T;    // 上一次PID运行的时间
    float Last_E;       // 上一次PID运行产生的误差
    float Last_I;       // 上一次PID运行产生的积分值

    float UpperLimit;
    float LowerLimit;

} PID_TypeDef;

void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd);
void PID_ChangeSP(PID_TypeDef *PID, float SP);
float PID_Compute(PID_TypeDef *PID, float FB);
void PID_LimitConfig(PID_TypeDef *PID, float Upper, float  Lower);

#endif //AFU1_CAIL_BOARD_PID_H