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

    PID->Last_T = 0;    // 上一次PID运行的时间
    PID->Last_E = 0;    // 上一次PID运行产生的误差
    PID->Last_I = 0;    // 上一次PID运行产生的积分值

    PID->UpperLimit = +3.4e+38f;
    PID->LowerLimit = -3.4e+38f;

}

void PID_ChangeSP(PID_TypeDef *PID, float SP)
{
    PID->Sp = SP;
}

float PID_Compute(PID_TypeDef *PID, float FB)
{
    float now_E = PID->Sp - FB;                                         // 获取误差
    uint64_t now_T = DWT_GetUs();                                       // 获取当前时间

    float deltaT = (now_T - PID->Last_T) * 1e-6f;                       // 计算时间间隔
    float Dev_E = (now_E-PID->Last_E) / deltaT;                         // 微分计算
    float Int_E = PID->Last_I + (now_E + PID->Last_E) * deltaT * 0.5;   // 积分值运算

    float COp = PID->Kp * now_E;                                        // 计算P项
    float COi = PID->Ki * Int_E;                                        // 计算I项
    float COd = PID->Kd * Dev_E;                                        // 计算D项
    float CO = COp + COd + COi;

    /* 更新数据 */
    PID->Last_T = now_T;
    PID->Last_E = now_E;
    PID->Last_I = Int_E;

    /* 输出限幅 */
    if (CO > PID->UpperLimit) CO = PID->UpperLimit;
    if (CO < PID->LowerLimit) CO = PID->LowerLimit;

    /* 积分限幅 */
    if ( PID->Last_I > PID->UpperLimit) PID->Last_I = PID->UpperLimit;
    if ( PID->Last_I < PID->LowerLimit) PID->Last_I = PID->LowerLimit;

    return CO;
}

void PID_LimitConfig(PID_TypeDef *PID, float Upper, float  Lower)
{
    PID->UpperLimit = Upper;
    PID->LowerLimit = Lower;
}


