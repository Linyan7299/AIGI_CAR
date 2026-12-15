#include "Common.h"

int16_t Clamp_I16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

float Clamp_F(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float Abs_F(float v)
{
    return (v < 0.0f) ? -v : v;
}

float Map_F(float x, float in_lo, float in_hi, float out_lo, float out_hi)
{
    if (in_hi == in_lo) return out_lo;
    return out_lo + (x - in_lo) * (out_hi - out_lo) / (in_hi - in_lo);
}

float Deadband_F(float v, float band)
{
    if (v > -band && v < band) return 0.0f;
    return v;
}

void LowPass_Init(LowPass *f)
{
    f->y = 0.0f;
    f->inited = 0;
}

float LowPass_Update(LowPass *f, float x, float alpha)
{
    if (!f->inited)
    {
        f->y = x;
        f->inited = 1;
    }
    else
    {
        f->y += alpha * (x - f->y);
    }
    return f->y;
}

void Slew_Init(Slew *s)
{
    s->y = 0.0f;
    s->inited = 0;
}

float Slew_Update(Slew *s, float target, float max_step)
{
    if (!s->inited)
    {
        s->y = target;
        s->inited = 1;
        return s->y;
    }
    if (target > s->y + max_step) s->y += max_step;
    else if (target < s->y - max_step) s->y -= max_step;
    else s->y = target;
    return s->y;
}
