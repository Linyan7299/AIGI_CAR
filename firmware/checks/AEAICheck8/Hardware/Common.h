#ifndef __COMMON_H
#define __COMMON_H

#include "stm32f10x.h"

#define PI_F        3.14159265f
#define RAD2DEG     57.2957795f
#define DEG2RAD     0.0174532925f

int16_t  Clamp_I16(int32_t v, int16_t lo, int16_t hi);
float    Clamp_F(float v, float lo, float hi);
float    Abs_F(float v);
float    Map_F(float x, float in_lo, float in_hi, float out_lo, float out_hi);
float    Deadband_F(float v, float band);

/* 一阶低通：y = y + alpha * (x - y) */
typedef struct {
    float y;
    uint8_t inited;
} LowPass;

void  LowPass_Init(LowPass *f);
float LowPass_Update(LowPass *f, float x, float alpha);

/* 斜率限制：每周期最多变化 max_step */
typedef struct {
    float y;
    uint8_t inited;
} Slew;

void  Slew_Init(Slew *s);
float Slew_Update(Slew *s, float target, float max_step);

#endif
