//
// Created by Jack on 2026/6/15.
//
#include "pid.h"
#include "dwt.h"



void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd)
{
    PID->Kp = Kp;
    PID->Ki = Ki;
    PID->Kd = Kd;
    PID->Sp = 0.0f;

    PID->last_T = 0;    // 上一次PID运行的时间
    PID->last_E = 0;    // 上一次PID运行产生的误差
    PID->last_I = 0;    // 上一次PID运行产生的积分值

}

void PID_ChangeSP(PID_TypeDef *PID, float SP)
{
    PID->Sp = SP;
}

float PID_Compute(PID_TypeDef *PID, float FB)
{
    float now_E = PID->Sp - FB;                                         // 获取误差
    uint64_t now_T = DWT_GetUs();                                       // 获取当前时间

    float deltaT = (now_T - PID->last_T) * 1e-6f;                       // 计算时间间隔
    float Dev_E = (now_E-PID->last_E) / deltaT;                         // 微分计算
    float Int_E = PID->last_I + (now_E + PID->last_E) * deltaT * 0.5;   // 积分值运算

    float COp = PID->Kp * now_E;                                        // 计算P项
    float COi = PID->Ki * Int_E;                                        // 计算I项
    float COd = PID->Kd * Dev_E;                                        // 计算D项
    float CO = COp + COd + COi;

    PID->last_T = now_T;
    PID->last_E = now_E;
    PID->last_I = Int_E;

    return CO;
}


