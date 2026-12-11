#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

typedef struct {
    float kp, ki, kd;
    float i_limit;
    float out_limit;
    float integral;
    float prev_err;
    uint8_t inited;
} PID;

void  PID_Init(PID *p, float kp, float ki, float kd, float out_limit, float i_limit);
void  PID_Reset(PID *p);
float PID_Update(PID *p, float target, float actual, float dt);

#endif
