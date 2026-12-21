#include "stm32f10x.h"
#include <math.h>
#include "Nav.h"
#include "Common.h"

/**
 * 到点导航（差速）
 *   1. 算目标方位角 bearing，与当前 yaw 求误差
 *   2. 误差大 → 原地转；误差小 → 边走边修正
 *   3. 距离 < ARRIVE 停车
 */
#define ARRIVE_MM     60.0f
#define HALF_TRACK    70.0f     /* 轮距一半，mm，实测后改 */
#define MAX_V         260.0f    /* mm/s */
#define MIN_V         70.0f
#define MAX_W         150.0f    /* deg/s */
#define KP_HEAD       2.2f
#define KV_DIST       1.0f
#define TURN_IN_PLACE 45.0f     /* 误差大于这个角度先原地转 */

static uint8_t s_active = 0;
static float   s_tx = 0.0f, s_ty = 0.0f;

void Nav_Init(void)
{
    s_active = 0;
    s_tx = s_ty = 0.0f;
}

void Nav_SetTarget(float x_mm, float y_mm)
{
    s_tx = x_mm;
    s_ty = y_mm;
    s_active = 1;
}

void Nav_Stop(void)
{
    s_active = 0;
}

uint8_t Nav_IsActive(void)
{
    return s_active;
}

void Nav_Update(float x, float y, float yaw,
                float *vL, float *vR, float dt)
{
    float dx, dy, dist, bearing, err, w, v, w_rad;

    (void)dt;

    if (!s_active)
    {
        *vL = 0.0f;
        *vR = 0.0f;
        return;
    }

    dx = s_tx - x;
    dy = s_ty - y;
    dist = sqrtf(dx * dx + dy * dy);

    if (dist < ARRIVE_MM)
    {
        s_active = 0;
        *vL = 0.0f;
        *vR = 0.0f;
        return;
    }

    bearing = atan2f(dy, dx) * RAD2DEG;
    err = bearing - yaw;
    while (err >  180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;

    w = Clamp_F(KP_HEAD * err, -MAX_W, MAX_W);

    if (Abs_F(err) > TURN_IN_PLACE)
    {
        v = 0.0f;                       /* 先对准 */
    }
    else
    {
        v = Clamp_F(KV_DIST * dist, MIN_V, MAX_V);
        v *= (1.0f - Abs_F(err) / 90.0f);   /* 偏差越大越减速 */
        if (v < MIN_V) v = MIN_V;
    }

    w_rad = w * DEG2RAD;
    *vL = Clamp_F(v - w_rad * HALF_TRACK, -MAX_V, MAX_V);
    *vR = Clamp_F(v + w_rad * HALF_TRACK, -MAX_V, MAX_V);
}
