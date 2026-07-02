//
// Created by Jack on 2026/6/15.
//

#include "pid.h"
#include "dwt.h"

#define PID_DEFAULT_LIMIT       3.4e+38f
#define PID_MIN_DELTA_TIME_S    1.0e-6f
#define PID_MAX_DELTA_TIME_S    1.0f

static float PID_Clamp(float value, float upper, float lower)
{
    if (value > upper)
    {
        return upper;
    }

    if (value < lower)
    {
        return lower;
    }

    return value;
}

void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd)
{
    PID->Kp = Kp;
    PID->Ki = Ki;
    PID->Kd = Kd;
    PID->Sp = 0.0f;

    PID->Last_T = 0;
    PID->Last_E = 0.0f;
    PID->Last_I = 0.0f;
    PID->Initialized = 0;

    PID->UpperLimit = PID_DEFAULT_LIMIT;
    PID->LowerLimit = -PID_DEFAULT_LIMIT;
    PID->IntegralUpperLimit = PID_DEFAULT_LIMIT;
    PID->IntegralLowerLimit = -PID_DEFAULT_LIMIT;
}

void PID_ChangeSP(PID_TypeDef *PID, float SP)
{
    PID->Sp = SP;
}

float PID_Compute(PID_TypeDef *PID, float FB)
{
    float now_E = PID->Sp - FB;
    uint64_t now_T = DWT_GetUs();

    if (!PID->Initialized)
    {
        PID->Last_T = now_T;
        PID->Last_E = now_E;
        PID->Initialized = 1;
        return PID_Clamp(PID->Kp * now_E + PID->Ki * PID->Last_I,
                         PID->UpperLimit,
                         PID->LowerLimit);
    }

    float deltaT = (float)(now_T - PID->Last_T) * 1.0e-6f;
    if (deltaT < PID_MIN_DELTA_TIME_S)
    {
        deltaT = PID_MIN_DELTA_TIME_S;
    }
    else if (deltaT > PID_MAX_DELTA_TIME_S)
    {
        deltaT = PID_MAX_DELTA_TIME_S;
    }

    float dev_E = (now_E - PID->Last_E) / deltaT;
    float int_E = PID->Last_I + (now_E + PID->Last_E) * deltaT * 0.5f;
    int_E = PID_Clamp(int_E, PID->IntegralUpperLimit, PID->IntegralLowerLimit);

    float CO = PID->Kp * now_E + PID->Ki * int_E + PID->Kd * dev_E;
    CO = PID_Clamp(CO, PID->UpperLimit, PID->LowerLimit);

    PID->Last_T = now_T;
    PID->Last_E = now_E;
    PID->Last_I = int_E;

    return CO;
}

void PID_LimitConfig(PID_TypeDef *PID, float Upper, float Lower)
{
    if (Upper < Lower)
    {
        float temp = Upper;
        Upper = Lower;
        Lower = temp;
    }

    PID->UpperLimit = Upper;
    PID->LowerLimit = Lower;

    if (PID->Ki > 0.0f)
    {
        PID->IntegralUpperLimit = Upper / PID->Ki;
        PID->IntegralLowerLimit = Lower / PID->Ki;
    }
    else
    {
        PID->IntegralUpperLimit = PID_DEFAULT_LIMIT;
        PID->IntegralLowerLimit = -PID_DEFAULT_LIMIT;
    }

    PID->Last_I = PID_Clamp(PID->Last_I,
                            PID->IntegralUpperLimit,
                            PID->IntegralLowerLimit);
}

void PID_Reset(PID_TypeDef *PID)
{
    PID->Last_T = 0;
    PID->Last_E = 0.0f;
    PID->Last_I = 0.0f;
    PID->Initialized = 0;
}
