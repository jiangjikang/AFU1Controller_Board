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
}

void PID_ChangeSP(PID_TypeDef *PID, float SP)
{


}

float PID_Compute(PID_TypeDef *PID, float FB)
{
    float error = PID->Sp - FB;     //
    float COp = PID->Kp * error;    //
    float COi = ;
    float COd = ;
    float CO = COp + COd + COi;
    return CO;
}


