#include "stm32f10x.h"                  // Device header
#include "PID.h"

static float PID_Abs(float x)
{
    return (x >= 0.0f) ? x : -x;
}

void PID_Init(PID_t *p)
{
    p->Target = 0.0f;
    p->Actual = 0.0f;
    p->Out = 0.0f;
    p->Error0 = 0.0f;
    p->Error1 = 0.0f;
    p->ErrorInt = 0.0f;
}

void PID_Update(PID_t *p)
{
    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;

    if (PID_Abs(p->Error0) < p->DeadBand)
    {
        p->Error0 = 0.0f;
    }

    if (p->Ki != 0.0f)
    {
        p->ErrorInt += p->Error0;

        if (p->IntegralMax > 0.0f)
        {
            if (p->ErrorInt > p->IntegralMax) { p->ErrorInt = p->IntegralMax; }
            if (p->ErrorInt < -p->IntegralMax) { p->ErrorInt = -p->IntegralMax; }
        }
    }
    else
    {
        p->ErrorInt = 0.0f;
    }

    p->Out = p->Kp * p->Error0
           + p->Ki * p->ErrorInt
           + p->Kd * (p->Error0 - p->Error1);

    if (p->Out > p->OutMax) { p->Out = p->OutMax; }
    if (p->Out < p->OutMin) { p->Out = p->OutMin; }
}
