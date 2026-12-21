#include "stm32f10x.h"
#include <math.h>
#include "Delay.h"
#include "Millis.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Attitude.h"
#include "Serial2.h"
#include "Protocol.h"
#include "PID.h"
#include "Common.h"
#include "OLED.h"
#include "stm32f10x_iwdg.h"

/*
 * AEAI 小车终轮固件
 *
 * 地面站只发高级指令：
 *   - MOVE(v_mm/s, yaw_rate_deg/s)       手动 W/A/D，可同时直行 + 转向
 *   - STRAIGHT(distance_mm, speed)       5m 直行按钮
 *   - TARGET(x_mm, y_mm, speed)          地图点击到点
 *   - STOP / CLEAR_ESTOP                 急停锁存 / 解除
 *   - HEARTBEAT                          链路心跳（丢链自动停车）
 *
 * 所有轮速闭环、左右轮差速、MPU6050 航向闭环都在 STM32 内完成。
 * 主循环里没有任何无界等待：UART 发送中断化，协议每轮限量解析，
 * 传感器 I2C 是固定时序，5m 起步前校准拆成非阻塞状态机，并启用 IWDG。
 *
 * 参数按现有实测值：轮径 65mm，1456 计数/轮圈，0.1401mm/计数。
 * 初始位置：6m×6m 地图中的 (1,1)m；上电车头方向即地图 45° 右上方向。
 */

#define MM_PER_COUNT          0.1401f
#define WHEEL_RPM_PER_MMS     0.29414f   /* 60 / (1456 * 0.1401) */
#define TRACK_HALF_MM         70.0f
#define MAP_SIZE_MM           6000.0f
#define START_X_MM            1000.0f
#define START_Y_MM            1000.0f
#define MAP_YAW_OFFSET_DEG    45.0f

/*
 * 上电一次性的电机/编码器方向自检。
 * 0.1m/s 也能跑的前提是编码器反馈方向必须和 PWM 正方向一致；
 * 只做一次、不做空闲重试，避免旧版本里串口指令反复触发 350ms 自检
 * 导致“地面站控制不动”的死循环。
 */
#define MOTOR_AUTO_CAL        1

#define CTRL_PERIOD_MS        10
#define TELEMETRY_PERIOD_MS   50
#define OLED_PERIOD_MS        200
#define CMD_TIMEOUT_MS        600
#define MOVE_TIMEOUT_MS       250
#define STRAIGHT_SETTLE_MS    100
#define STRAIGHT_PREP_MAX_MS  3000

/* 直行/航向参数 */
#define STRAIGHT_ACCEL_MMS2   800.0f
#define STRAIGHT_DECEL_MMS2   700.0f
#define STRAIGHT_MIN_SPEED    60.0f
#define STRAIGHT_STOP_TOL_MM  2.0f
#define HEAD_KP               2.2f      /* mm/s 轮速差 / deg */
#define HEAD_KD               0.25f     /* mm/s 轮速差 / (deg/s) */
#define HEAD_BALANCE          0.15f     /* mm/s 轮速差 / mm 左右里程差 */
#define TURN_RATE_KP          0.25f     /* mm/s 轮速差 / (deg/s) */

/* 到点导航参数 */
#define NAV_ARRIVE_MM         60.0f
#define NAV_TURN_IN_PLACE     25.0f
#define NAV_MAX_TURN_DPS      80.0f
#define NAV_TURN_KP           2.0f
#define NAV_DECEL_MMS2        500.0f
#define NAV_MIN_SPEED         60.0f

typedef enum {
    MODE_IDLE = 0,
    MODE_MANUAL = 1,
    MODE_PREP = 2,
    MODE_STRAIGHT = 3,
    MODE_NAV = 4,
    MODE_ESTOP = 5,
    MODE_LINK_LOST = 6
} Mode;

static PID pidL, pidR;
static Mode mode = MODE_IDLE;

static int8_t   encSgnL = 1, encSgnR = 1;
static uint8_t  imu_ok = 0;
static uint8_t  estop_latched = 0;
static uint8_t  prep_cal_active = 0;

static float    pos_x = START_X_MM, pos_y = START_Y_MM;
static float    map_yaw = MAP_YAW_OFFSET_DEG;
static float    vL = 0.0f, vR = 0.0f;
static float    vLf = 0.0f, vRf = 0.0f;
static float    avg_speed = 0.0f;
static float    rpm_avg = 0.0f;

static uint32_t last_ctrl_ms = 0;
static uint32_t last_tele_ms = 0;
static uint32_t last_oled_ms = 0;
static uint32_t last_imu_check_ms = 0;
static uint8_t  tele_seq = 0;

/* 自动直行 */
static float    st_target_mm = 0.0f;
static float    st_speed_mms = 0.0f;
static float    st_heading = MAP_YAW_OFFSET_DEG;
static float    st_travel_mm = 0.0f;
static float    st_dL = 0.0f, st_dR = 0.0f;
static float    st_ramp_mms = 0.0f;
static uint32_t prep_start_ms = 0;
static uint32_t prep_still_ms = 0;

/* 手动 W/A/D */
static float    manual_v_mms = 0.0f;
static float    manual_w_dps = 0.0f;
static float    manual_heading = MAP_YAW_OFFSET_DEG;
static float    manual_dL = 0.0f, manual_dR = 0.0f;

/* 到点导航 */
static float    nav_tx_mm = START_X_MM, nav_ty_mm = START_Y_MM;
static float    nav_speed_mms = 0.0f;

static float Wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

static float SpeedLimitFromDistance(float remaining, float decel, float max_speed)
{
    float limit;
    if (remaining <= 0.0f) return 0.0f;
    limit = sqrtf(2.0f * decel * remaining);
    if (limit > max_speed) limit = max_speed;
    return limit;
}

static char ModeChar(Mode m)
{
    switch (m)
    {
    case MODE_IDLE:      return 'I';
    case MODE_MANUAL:    return 'M';
    case MODE_PREP:      return 'P';
    case MODE_STRAIGHT:  return 'S';
    case MODE_NAV:       return 'N';
    case MODE_ESTOP:     return 'E';
    case MODE_LINK_LOST: return 'L';
    default:             return '?';
    }
}

static void MotionStop(void)
{
    Motor_Stop();
    PID_Reset(&pidL);
    PID_Reset(&pidR);
}

static void SetMode(Mode m)
{
    if (mode != m)
    {
        MotionStop();
        mode = m;
    }
}

/*
 * 航向闭环：输入目标航向，输出左右轮“半差速”u（mm/s）。
 * 正 u：右轮加速/左轮减速，车头向左转。
 * 符号与当前 MPU 安装方向绑定；实车若方向相反，改 YAW_SIGN 即可。
 */
static float HeadingSteer(float target_heading, float forward_speed, float balance_mm)
{
    float e, u, umax;

    if (!imu_ok) return 0.0f;

    e = Wrap180(target_heading - map_yaw);
    u = HEAD_KP * e - HEAD_KD * Attitude_GetYawRate() + HEAD_BALANCE * balance_mm;

    umax = 0.35f * forward_speed + 30.0f;
    if (umax > 300.0f) umax = 300.0f;
    if (umax > forward_speed) umax = forward_speed;
    if (umax < 0.0f) umax = 0.0f;
    if (u > umax) u = umax;
    if (u < -umax) u = -umax;
    return u;
}

/* 转向角速度闭环：前馈 + MPU yaw 角速度闭环修正 */
static float TurnRateSteer(float target_rate_dps)
{
    float ff = TRACK_HALF_MM * (target_rate_dps * DEG2RAD);
    float corr = 0.0f;
    float u;

    if (imu_ok)
        corr = TURN_RATE_KP * (target_rate_dps - Attitude_GetYawRate());

    u = ff + corr;
    if (u > 600.0f) u = 600.0f;
    if (u < -600.0f) u = -600.0f;
    return u;
}

static void BeginStraight(int16_t dist_mm, int16_t speed_mms)
{
    if (estop_latched || !imu_ok) return;
    if (dist_mm <= 0 || speed_mms <= 0) return;

    manual_v_mms = 0.0f;
    manual_w_dps = 0.0f;

    st_target_mm = (float)dist_mm;
    st_speed_mms = (float)speed_mms;
    st_heading = map_yaw;
    st_travel_mm = 0.0f;
    st_dL = 0.0f;
    st_dR = 0.0f;
    st_ramp_mms = 0.0f;
    prep_cal_active = 0;
    prep_start_ms = Millis_Get();
    prep_still_ms = prep_start_ms;
    SetMode(MODE_PREP);
}

static void BeginNav(int16_t x_mm, int16_t y_mm, int16_t speed_mms)
{
    if (estop_latched || !imu_ok) return;
    if (speed_mms <= 0) return;

    manual_v_mms = 0.0f;
    manual_w_dps = 0.0f;

    nav_tx_mm = Clamp_F((float)x_mm, 0.0f, MAP_SIZE_MM);
    nav_ty_mm = Clamp_F((float)y_mm, 0.0f, MAP_SIZE_MM);
    nav_speed_mms = (float)speed_mms;
    SetMode(MODE_NAV);
}

static void HandleMoveCommand(void)
{
    int16_t v_raw = g_move_v_mms;
    int16_t w_raw = g_move_yaw_dps;
    float v, w;

    if (estop_latched) return;

    v = (v_raw < 0) ? 0.0f : (float)v_raw;
    w = (float)w_raw;

    /* 0,0 只解除手动；不要误取消正在执行的自动直行/到点 */
    if (v == 0.0f && w == 0.0f)
    {
        if (mode == MODE_MANUAL)
        {
            manual_v_mms = 0.0f;
            manual_w_dps = 0.0f;
            SetMode(MODE_IDLE);
        }
        return;
    }

    if (mode != MODE_MANUAL)
    {
        manual_heading = map_yaw;
        manual_dL = 0.0f;
        manual_dR = 0.0f;
        SetMode(MODE_MANUAL);
    }
    else if (manual_w_dps != 0.0f && w == 0.0f)
    {
        /* 松开 A/D 后继续按 W：以当前车头为新直行航向 */
        manual_heading = map_yaw;
        manual_dL = 0.0f;
        manual_dR = 0.0f;
    }

    manual_v_mms = v;
    manual_w_dps = w;
}

static void ProcessCommands(void)
{
    if (g_stop_flag)
    {
        g_stop_flag = 0;
        estop_latched = 1;
        manual_v_mms = 0.0f;
        manual_w_dps = 0.0f;
        prep_cal_active = 0;
        SetMode(MODE_ESTOP);
        MotionStop();
    }

    if (g_clear_estop_flag)
    {
        g_clear_estop_flag = 0;
        if (estop_latched)
        {
            estop_latched = 0;
            manual_v_mms = 0.0f;
            manual_w_dps = 0.0f;
            SetMode(MODE_IDLE);
        }
    }

    if (g_straight_flag)
    {
        g_straight_flag = 0;
        BeginStraight(g_straight_dist_mm, g_straight_speed_mms);
    }

    if (g_target_flag)
    {
        g_target_flag = 0;
        BeginNav(g_target_x_mm, g_target_y_mm, g_target_speed_mms);
    }

    if (g_move_flag)
    {
        g_move_flag = 0;
        HandleMoveCommand();
    }
}

/*
 * 链路/手动指令看门狗。任何有效指令（含心跳）刷新 g_any_cmd_ms；
 * 手动模式还要求 MOVE 以 >=4Hz 刷新，防止按键释放帧丢失后继续跑。
 */
static void CheckTimeouts(uint32_t now)
{
    if (estop_latched) return;

    if (mode == MODE_MANUAL || mode == MODE_PREP ||
        mode == MODE_STRAIGHT || mode == MODE_NAV)
    {
        if ((now - g_any_cmd_ms) > CMD_TIMEOUT_MS)
        {
            manual_v_mms = 0.0f;
            manual_w_dps = 0.0f;
            prep_cal_active = 0;
            SetMode(MODE_LINK_LOST);
            return;
        }

        if (mode == MODE_MANUAL && (now - g_move_ms) > MOVE_TIMEOUT_MS)
        {
            manual_v_mms = 0.0f;
            manual_w_dps = 0.0f;
            SetMode(MODE_IDLE);
        }
    }
    else if (mode == MODE_LINK_LOST)
    {
        if ((now - g_any_cmd_ms) <= CMD_TIMEOUT_MS)
            SetMode(MODE_IDLE);
    }
}

static void OutputTargets(float tl, float tr, float dt)
{
    int16_t pwm_l, pwm_r;

    if (tl > 2000.0f) tl = 2000.0f;
    if (tl < -2000.0f) tl = -2000.0f;
    if (tr > 2000.0f) tr = 2000.0f;
    if (tr < -2000.0f) tr = -2000.0f;

    if (fabsf(tl) < 0.5f && fabsf(tr) < 0.5f)
    {
        MotionStop();
        return;
    }

    pwm_l = (int16_t)PID_Update(&pidL, tl, vLf, dt);
    pwm_r = (int16_t)PID_Update(&pidR, tr, vRf, dt);
    Motor_SetLeft(pwm_l);
    Motor_SetRight(pwm_r);
}

static void ControlStep(uint32_t now)
{
    float dt;
    float tl = 0.0f, tr = 0.0f;
    int16_t cntL, cntR;
    uint8_t drive = 0;

    dt = (float)(now - last_ctrl_ms) / 1000.0f;
    last_ctrl_ms = now;
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.2f) dt = 0.2f;

    /* 1. 轮速与里程 */
    cntL = Encoder_GetLeft();
    cntR = Encoder_GetRight();
    vL = (float)cntL * (float)encSgnL * MM_PER_COUNT / dt;
    vR = (float)cntR * (float)encSgnR * MM_PER_COUNT / dt;

    if (mode == MODE_IDLE || mode == MODE_ESTOP ||
        mode == MODE_LINK_LOST || mode == MODE_PREP)
    {
        if (fabsf(vL) < 25.0f && fabsf(vR) < 25.0f)
        {
            vL = 0.0f;
            vR = 0.0f;
        }
    }

    vLf += 0.30f * (vL - vLf);
    vRf += 0.30f * (vR - vRf);
    avg_speed = (vLf + vRf) * 0.5f;
    rpm_avg = (fabsf(vLf) + fabsf(vRf)) * 0.5f * WHEEL_RPM_PER_MMS;

    /* 2. 姿态 */
    if (imu_ok)
    {
        if (!(mode == MODE_PREP && prep_cal_active))
            Attitude_Update(dt);
        map_yaw = Wrap180(Attitude_GetYaw() + MAP_YAW_OFFSET_DEG);
    }

    /* 3. 里程推算（使用地图坐标航向） */
    {
        float d = (vL + vR) * 0.5f * dt;
        pos_x += d * cosf(map_yaw * DEG2RAD);
        pos_y += d * sinf(map_yaw * DEG2RAD);
    }

    /* 4. 各模式运动控制 */
    switch (mode)
    {
    case MODE_IDLE:
    case MODE_ESTOP:
    case MODE_LINK_LOST:
        break;

    case MODE_PREP:
        manual_v_mms = 0.0f;
        manual_w_dps = 0.0f;
        if (!imu_ok)
        {
            SetMode(MODE_IDLE);
            break;
        }
        if (now - prep_start_ms > STRAIGHT_PREP_MAX_MS)
        {
            SetMode(MODE_IDLE);
            break;
        }
        if (!prep_cal_active)
        {
            if (fabsf(vL) < 25.0f && fabsf(vR) < 25.0f &&
                fabsf(Attitude_GetYawRate()) < 3.0f)
            {
                if ((now - prep_still_ms) >= STRAIGHT_SETTLE_MS)
                {
                    Attitude_StartBiasCal();
                    prep_cal_active = 1;
                }
            }
            else
            {
                prep_still_ms = now;
            }
        }
        else if (Attitude_BiasCalStep())
        {
            prep_cal_active = 0;
            st_heading = Wrap180(Attitude_GetYaw() + MAP_YAW_OFFSET_DEG);
            st_travel_mm = 0.0f;
            st_dL = 0.0f;
            st_dR = 0.0f;
            st_ramp_mms = 0.0f;
            SetMode(MODE_STRAIGHT);
        }
        break;

    case MODE_STRAIGHT:
        if (st_target_mm <= 0.0f)
        {
            SetMode(MODE_IDLE);
            break;
        }

        st_dL += vL * dt;
        st_dR += vR * dt;
        st_travel_mm = (st_dL + st_dR) * 0.5f;

        if (st_travel_mm >= st_target_mm - STRAIGHT_STOP_TOL_MM)
        {
            SetMode(MODE_IDLE);
            break;
        }
        else
        {
            float remaining = st_target_mm - st_travel_mm;
            float v_go, v_dec, min_go, u;

            st_ramp_mms += STRAIGHT_ACCEL_MMS2 * dt;
            if (st_ramp_mms > st_speed_mms) st_ramp_mms = st_speed_mms;

            v_go = st_ramp_mms;
            v_dec = SpeedLimitFromDistance(remaining, STRAIGHT_DECEL_MMS2, st_speed_mms);
            if (v_go > v_dec) v_go = v_dec;

            min_go = (st_speed_mms < STRAIGHT_MIN_SPEED) ? st_speed_mms : STRAIGHT_MIN_SPEED;
            if (v_go < min_go) v_go = min_go;

            u = HeadingSteer(st_heading, v_go, st_dL - st_dR);
            tl = v_go - u;
            tr = v_go + u;
            drive = 1;
        }
        break;

    case MODE_MANUAL:
        if (manual_v_mms > 0.0f && manual_w_dps == 0.0f)
        {
            float u;
            manual_dL += vL * dt;
            manual_dR += vR * dt;
            u = HeadingSteer(manual_heading, manual_v_mms, manual_dL - manual_dR);
            tl = manual_v_mms - u;
            tr = manual_v_mms + u;
            drive = 1;
        }
        else if (manual_w_dps != 0.0f)
        {
            float u = TurnRateSteer(manual_w_dps);
            tl = manual_v_mms - u;
            tr = manual_v_mms + u;
            drive = 1;
        }
        else
        {
            SetMode(MODE_IDLE);
        }
        break;

    case MODE_NAV:
        {
            float dx = nav_tx_mm - pos_x;
            float dy = nav_ty_mm - pos_y;
            float dist = sqrtf(dx * dx + dy * dy);
            float bearing, err, u;

            if (dist <= NAV_ARRIVE_MM)
            {
                SetMode(MODE_IDLE);
                break;
            }

            bearing = atan2f(dy, dx) * RAD2DEG;
            err = Wrap180(bearing - map_yaw);

            if (fabsf(err) > NAV_TURN_IN_PLACE)
            {
                float rate = Clamp_F(NAV_TURN_KP * err, -NAV_MAX_TURN_DPS, NAV_MAX_TURN_DPS);
                u = TurnRateSteer(rate);
                tl = -u;
                tr = u;
                drive = 1;
            }
            else
            {
                float forward = SpeedLimitFromDistance(dist - NAV_ARRIVE_MM,
                                                      NAV_DECEL_MMS2, nav_speed_mms);
                if (forward < NAV_MIN_SPEED) forward = NAV_MIN_SPEED;
                if (forward > nav_speed_mms) forward = nav_speed_mms;

                u = HeadingSteer(bearing, forward, 0.0f);
                tl = forward - u;
                tr = forward + u;
                drive = 1;
            }
        }
        break;
    }

    /* 5. 电机输出 */
    if (drive)
    {
        OutputTargets(tl, tr, dt);
    }
    else
    {
        MotionStop();
    }

    /* 6. 遥测 20Hz */
    if ((now - last_tele_ms) >= TELEMETRY_PERIOD_MS)
    {
        uint8_t flags = 0;

        last_tele_ms = now;

        if (imu_ok) flags |= 0x01;
        if (estop_latched) flags |= 0x02;
        if (mode == MODE_PREP && prep_cal_active) flags |= 0x04;

        tele_seq++;

        (void)Protocol_SendTelemetry(
            (int16_t)(pos_x >= 0 ? pos_x + 0.5f : pos_x - 0.5f),
            (int16_t)(pos_y >= 0 ? pos_y + 0.5f : pos_y - 0.5f),
            (int16_t)(map_yaw >= 0 ? map_yaw * 10.0f + 0.5f : map_yaw * 10.0f - 0.5f),
            (int16_t)(Attitude_GetRoll() >= 0 ? Attitude_GetRoll() * 10.0f + 0.5f
                                              : Attitude_GetRoll() * 10.0f - 0.5f),
            (int16_t)(Attitude_GetPitch() >= 0 ? Attitude_GetPitch() * 10.0f + 0.5f
                                               : Attitude_GetPitch() * 10.0f - 0.5f),
            (int16_t)(avg_speed >= 0 ? avg_speed + 0.5f : avg_speed - 0.5f),
            (int16_t)(rpm_avg + 0.5f),
            (uint8_t)mode,
            flags,
            tele_seq);
    }
}

static void CheckIMUHealth(uint32_t now)
{
    uint8_t id;

    if (!imu_ok) return;
    if ((now - last_imu_check_ms) < 1000u) return;
    last_imu_check_ms = now;

    id = MPU6050_GetID();
    if (id != 0x68 && id != 0x70)
    {
        imu_ok = 0;
        prep_cal_active = 0;
        if (mode == MODE_PREP || mode == MODE_STRAIGHT || mode == MODE_NAV)
            SetMode(MODE_IDLE);
    }
}

/* ---------------- OLED 显示：转速 + 车速 + 航向 + 位置 ---------------- */

static void OLED_ShowCenti(uint8_t line, uint8_t col, float value)
{
    uint32_t v = (uint32_t)(fabsf(value) * 100.0f + 0.5f);
    if (v > 9999) v = 9999;
    OLED_ShowNum(line, col, v / 100, 1);
    OLED_ShowChar(line, col + 1, '.');
    OLED_ShowNum(line, col + 2, v % 100, 2);
}

static void UpdateOLED(void)
{
    OLED_ShowString(1, 1, "RPM ");
    OLED_ShowNum(1, 5, (uint32_t)(rpm_avg + 0.5f), 4);

    OLED_ShowString(2, 1, "V ");
    OLED_ShowCenti(2, 3, avg_speed / 1000.0f);
    OLED_ShowString(2, 6, "m/s");

    if (imu_ok)
    {
        OLED_ShowString(3, 1, "YAW ");
        OLED_ShowSignedNum(3, 5, (int32_t)(map_yaw >= 0 ? map_yaw + 0.5f : map_yaw - 0.5f), 3);
        OLED_ShowChar(3, 10, ModeChar(mode));
    }
    else
    {
        OLED_ShowString(3, 1, "MPU FAIL        ");
    }

    if (estop_latched)
    {
        OLED_ShowString(4, 1, "E-STOP          ");
    }
    else
    {
        OLED_ShowChar(4, 1, 'X');
        OLED_ShowCenti(4, 2, pos_x / 1000.0f);
        OLED_ShowString(4, 6, " Y");
        OLED_ShowCenti(4, 8, pos_y / 1000.0f);
    }
}

int main(void)
{
    uint32_t now;
    int16_t cntL, cntR;

    OLED_Init();
    OLED_ShowString(1, 1, "AEAI CAR");
    OLED_ShowString(2, 1, "BOOT");

    Motor_Init();
    Encoder_Init();
    MotionStop();

#if MOTOR_AUTO_CAL
    /*
     * 仅上电时短转一次，读编码器计数方向；不放进控制循环、不重试。
     * 这一步车会轻动一下，属正常。上电后等它停下，再进入联调。
     */
    OLED_ShowString(2, 1, "MOTOR CAL");
    Delay_ms(200);
    (void)Encoder_GetLeft();
    (void)Encoder_GetRight();
    Motor_SetLeft(60);
    Motor_SetRight(60);
    Delay_ms(350);
    cntL = Encoder_GetLeft();
    cntR = Encoder_GetRight();
    MotionStop();
    if (cntL < 0) encSgnL = -1;
    if (cntR < 0) encSgnR = -1;
    Delay_ms(200);
    MotionStop();
#endif

    /* 电机自检结束后再做陀螺零偏校准，确保校准过程静止 */
    imu_ok = (MPU6050_Init() == 0) ? 1 : 0;
    if (imu_ok)
    {
        OLED_ShowString(2, 1, "GYRO CAL");
        Attitude_Init();
        Attitude_SetYaw(0.0f);          /* 当前车头 = 地图 45° 正方向 */
    }
    else
    {
        OLED_ShowString(2, 1, "MPU FAIL");
    }

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Serial2_Init(9600);                 /* HC-05 当前 9600 */
    Protocol_Init();
    Millis_Init();

    PID_Init(&pidL, 0.7f, 0.15f, 0.0f, 100.0f, 40.0f);
    PID_Init(&pidR, 0.7f, 0.15f, 0.0f, 100.0f, 40.0f);

    pos_x = START_X_MM;
    pos_y = START_Y_MM;
    map_yaw = MAP_YAW_OFFSET_DEG;
    mode = MODE_IDLE;
    estop_latched = 0;

    /* IWDG：约 2s 超时，主循环卡死自动复位；启动阶段后再使能 */
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(1250);
    IWDG_ReloadCounter();
    IWDG_Enable();

    last_ctrl_ms = Millis_Get();
    last_tele_ms = last_ctrl_ms;
    last_oled_ms = last_ctrl_ms - OLED_PERIOD_MS;
    last_imu_check_ms = last_ctrl_ms;

    OLED_Clear();

    while (1)
    {
        /* 串口解析在主循环，每轮最多一帧；急停命令能在毫秒级处理 */
        Protocol_Feed();
        ProcessCommands();

        now = Millis_Get();
        CheckTimeouts(now);
        CheckIMUHealth(now);

        if ((now - last_ctrl_ms) >= CTRL_PERIOD_MS)
            ControlStep(now);

        if ((now - last_oled_ms) >= OLED_PERIOD_MS)
        {
            last_oled_ms = now;
            UpdateOLED();
        }

        IWDG_ReloadCounter();
        Delay_ms(1);
    }
}
