#include "PID.h"

void PID_Init(PID *p, float kp, float ki, float kd, float out_limit, float i_limit)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->out_limit = out_limit;
    p->i_limit = i_limit;
    p->integral = 0.0f;
    p->prev_err = 0.0f;
    p->inited = 0;
}

void PID_Reset(PID *p)
{
    p->integral = 0.0f;
    p->prev_err = 0.0f;
    p->inited = 0;
}

float PID_Update(PID *p, float target, float actual, float dt)
{
    float err = target - actual;
    float deriv = 0.0f;
    float out;

    if (dt <= 0.0f) dt = 0.001f;

    p->integral += err * dt;
    if (p->integral >  p->i_limit) p->integral =  p->i_limit;
    if (p->integral < -p->i_limit) p->integral = -p->i_limit;

    if (p->inited) deriv = (err - p->prev_err) / dt;
    p->prev_err = err;
    p->inited = 1;

    out = p->kp * err + p->ki * p->integral + p->kd * deriv;

    if (out >  p->out_limit) out =  p->out_limit;
    if (out < -p->out_limit) out = -p->out_limit;
    return out;
}
