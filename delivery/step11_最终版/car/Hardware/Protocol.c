#include "stm32f10x.h"
#include "Protocol.h"
#include "Serial2.h"
#include "Millis.h"

volatile uint8_t  g_stop_flag        = 0;
volatile uint8_t  g_clear_estop_flag = 0;
volatile uint8_t  g_move_flag        = 0;
volatile uint8_t  g_straight_flag    = 0;
volatile uint8_t  g_target_flag      = 0;

int16_t           g_move_v_mms       = 0;
int16_t           g_move_yaw_dps     = 0;
int16_t           g_straight_dist_mm = 0;
int16_t           g_straight_speed_mms = 0;
int16_t           g_target_x_mm      = 0;
int16_t           g_target_y_mm      = 0;
int16_t           g_target_speed_mms = 0;

volatile uint32_t g_move_ms          = 0;
volatile uint32_t g_any_cmd_ms       = 0;

static uint8_t  s_buf[PROTO_MAX_FRAME];
static uint8_t  s_len = 0;
static uint8_t  s_need = 0;

static uint8_t CRC8(const uint8_t *data, uint8_t n)
{
    uint8_t crc = 0, i, b;
    for (i = 0; i < n; i++)
    {
        crc ^= data[i];
        for (b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

static int16_t ReadI16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint8_t BuildFrame(uint8_t type, const uint8_t *payload, uint8_t len,
                          uint8_t *frame)
{
    uint8_t i, crc;

    frame[0] = FRAME_HEAD0;
    frame[1] = FRAME_HEAD1;
    frame[2] = len;
    frame[3] = type;
    for (i = 0; i < len; i++) frame[4 + i] = payload[i];
    crc = CRC8(&frame[2], (uint8_t)(len + 2));
    frame[4 + len] = crc;
    return (uint8_t)(len + 5);
}

void Protocol_Init(void)
{
    s_len = 0;
    s_need = 0;
    g_stop_flag = 0;
    g_clear_estop_flag = 0;
    g_move_flag = 0;
    g_straight_flag = 0;
    g_target_flag = 0;
    g_move_ms = 0;
    g_any_cmd_ms = 0;
}

static void HandleFrame(uint8_t type, uint8_t len, const uint8_t *p)
{
    uint32_t now = Millis_Get();

    if (type == TYPE_STOP && len == 0)
    {
        g_stop_flag = 1;
        g_any_cmd_ms = now;
    }
    else if (type == TYPE_CLEAR_ESTOP && len == 0)
    {
        g_clear_estop_flag = 1;
        g_any_cmd_ms = now;
    }
    else if (type == TYPE_MOVE && len == 4)
    {
        g_move_v_mms   = ReadI16(&p[0]);
        g_move_yaw_dps = ReadI16(&p[2]);
        g_move_ms      = now;
        g_any_cmd_ms   = now;
        g_move_flag    = 1;
    }
    else if (type == TYPE_STRAIGHT && len == 4)
    {
        g_straight_dist_mm    = ReadI16(&p[0]);
        g_straight_speed_mms  = ReadI16(&p[2]);
        g_any_cmd_ms          = now;
        g_straight_flag       = 1;
    }
    else if (type == TYPE_TARGET && len == 6)
    {
        g_target_x_mm      = ReadI16(&p[0]);
        g_target_y_mm      = ReadI16(&p[2]);
        g_target_speed_mms = ReadI16(&p[4]);
        g_any_cmd_ms       = now;
        g_target_flag      = 1;
    }
    else if (type == TYPE_HEARTBEAT && len == 0)
    {
        g_any_cmd_ms = now;
    }
}

/*
 * 每次最多处理 32 个字节，并且最多交付一帧有效命令。
 * 这样即使蓝牙端连续灌数据，主循环也能及时回到急停/控制路径；
 * 不采用“直到串口读空为止”的无界循环，避免输入洪泛时饿死控制。
 */
void Protocol_Feed(void)
{
    uint8_t i;
    int16_t c;

    for (i = 0; i < 32; i++)
    {
        uint8_t byte;
        uint8_t len;

        c = Serial2_ReadByte();
        if (c < 0)
            break;
        byte = (uint8_t)c;

        if (s_len == 0)
        {
            if (byte == FRAME_HEAD0)
                s_buf[s_len++] = byte;
        }
        else if (s_len == 1)
        {
            if (byte == FRAME_HEAD1)
                s_buf[s_len++] = byte;
            else if (byte == FRAME_HEAD0)
                s_len = 1;
            else
                s_len = 0;
        }
        else
        {
            s_buf[s_len++] = byte;

            if (s_len == 4)
            {
                len = s_buf[2];
                if (len > PROTO_MAX_PAYLOAD)
                {
                    s_len = 0;
                    s_need = 0;
                    continue;
                }
                s_need = (uint8_t)(len + 5);
            }

            if (s_len >= 4 && s_len == s_need)
            {
                uint8_t type = s_buf[3];
                uint8_t payload_len = s_buf[2];

                if (CRC8(&s_buf[2], (uint8_t)(payload_len + 2)) == s_buf[s_len - 1])
                {
                    HandleFrame(type, payload_len, &s_buf[4]);
                    s_len = 0;
                    s_need = 0;
                    return;               /* 一次只交付一帧，保证命令顺序 */
                }

                /* CRC 错：丢掉这个头，重新同步 */
                s_len = 0;
                s_need = 0;
            }
        }
    }
}

uint8_t Protocol_SendTelemetry(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg,
                               int16_t roll_ddeg, int16_t pitch_ddeg,
                               int16_t speed_mms, int16_t rpm,
                               uint8_t mode, uint8_t flags, uint8_t seq)
{
    uint8_t p[18];
    uint8_t frame[PROTO_MAX_FRAME];
    uint8_t n;

    p[0] = PROTOCOL_VERSION;
    p[1] = (uint8_t)(x_mm & 0xFF);        p[2]  = (uint8_t)(x_mm >> 8);
    p[3] = (uint8_t)(y_mm & 0xFF);        p[4]  = (uint8_t)(y_mm >> 8);
    p[5] = (uint8_t)(yaw_ddeg & 0xFF);    p[6]  = (uint8_t)(yaw_ddeg >> 8);
    p[7] = (uint8_t)(roll_ddeg & 0xFF);   p[8]  = (uint8_t)(roll_ddeg >> 8);
    p[9] = (uint8_t)(pitch_ddeg & 0xFF);  p[10] = (uint8_t)(pitch_ddeg >> 8);
    p[11] = (uint8_t)(speed_mms & 0xFF);  p[12] = (uint8_t)(speed_mms >> 8);
    p[13] = (uint8_t)(rpm & 0xFF);        p[14] = (uint8_t)(rpm >> 8);
    p[15] = mode;
    p[16] = flags;
    p[17] = seq;

    n = BuildFrame(TYPE_TELEMETRY, p, 18, frame);
    return Serial2_SendFrame(frame, n);
}

void Protocol_SendPose(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg, int16_t v_mms)
{
    uint8_t p[8];
    uint8_t frame[PROTO_MAX_FRAME];
    uint8_t n;

    p[0] = (uint8_t)(x_mm & 0xFF);      p[1] = (uint8_t)(x_mm >> 8);
    p[2] = (uint8_t)(y_mm & 0xFF);      p[3] = (uint8_t)(y_mm >> 8);
    p[4] = (uint8_t)(yaw_ddeg & 0xFF);  p[5] = (uint8_t)(yaw_ddeg >> 8);
    p[6] = (uint8_t)(v_mms & 0xFF);     p[7] = (uint8_t)(v_mms >> 8);

    n = BuildFrame(TYPE_POSE, p, 8, frame);
    (void)Serial2_SendFrame(frame, n);
}
