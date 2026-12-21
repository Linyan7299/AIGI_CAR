#include "stm32f10x.h"
#include "Protocol.h"
#include "Serial2.h"

volatile uint8_t g_target_ready = 0;
volatile uint8_t g_stop_flag    = 0;
int16_t          g_target_x = 0;
int16_t          g_target_y = 0;
volatile uint16_t g_manual_beat = 0;
volatile uint16_t g_rx_frames = 0;
int16_t          g_manual_vl = 0;
int16_t          g_manual_vr = 0;
volatile uint8_t g_spin_flag = 0;
int16_t          g_spin_deg = 0;
volatile uint8_t g_straight_flag = 0;
int16_t          g_straight_dist = 0;
int16_t          g_straight_speed = 0;

static uint8_t  s_buf[32];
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

static void SendFrame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t body[34];
    uint8_t i, crc;

    body[0] = len;
    body[1] = type;
    for (i = 0; i < len; i++) body[2 + i] = payload[i];
    crc = CRC8(body, (uint8_t)(len + 2));

    Serial2_SendByte(FRAME_HEAD0);
    Serial2_SendByte(FRAME_HEAD1);
    Serial2_SendArray(body, (uint8_t)(len + 2));
    Serial2_SendByte(crc);
}

void Protocol_Init(void)
{
    s_len = 0;
    s_need = 0;
}

void Protocol_SendPose(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg, int16_t v_mms)
{
    uint8_t p[8];
    p[0] = (uint8_t)(x_mm & 0xFF);        p[1] = (uint8_t)(x_mm >> 8);
    p[2] = (uint8_t)(y_mm & 0xFF);        p[3] = (uint8_t)(y_mm >> 8);
    p[4] = (uint8_t)(yaw_ddeg & 0xFF);    p[5] = (uint8_t)(yaw_ddeg >> 8);
    p[6] = (uint8_t)(v_mms & 0xFF);       p[7] = (uint8_t)(v_mms >> 8);
    SendFrame(TYPE_POSE, p, 8);
}

void Protocol_SendStatus(uint8_t mode, int8_t sgn_l, int8_t sgn_r, uint8_t flags,
                         uint16_t rx, int16_t tv_l, int16_t tv_r)
{
    uint8_t p[10];
    p[0] = mode;
    p[1] = (uint8_t)sgn_l;
    p[2] = (uint8_t)sgn_r;
    p[3] = flags;
    p[4] = (uint8_t)(rx & 0xFF);     p[5] = (uint8_t)(rx >> 8);
    p[6] = (uint8_t)(tv_l & 0xFF);   p[7] = (uint8_t)(tv_l >> 8);
    p[8] = (uint8_t)(tv_r & 0xFF);   p[9] = (uint8_t)(tv_r >> 8);
    SendFrame(TYPE_STATUS, p, 10);
}

void Protocol_Feed(void)
{
    int16_t c;
    while ((c = Serial2_ReadByte()) >= 0)
    {
        uint8_t byte = (uint8_t)c;

        if (s_len == 0)
        {
            if (byte == FRAME_HEAD0) s_buf[s_len++] = byte;
        }
        else if (s_len == 1)
        {
            if (byte == FRAME_HEAD1) s_buf[s_len++] = byte;
            else s_len = 0;
        }
        else
        {
            s_buf[s_len++] = byte;

            if (s_len == 4)          /* 头 + LEN + TYPE */
            {
                s_need = (uint8_t)(4 + s_buf[2] + 1);
                if (s_need > sizeof(s_buf)) { s_len = 0; continue; }
            }

            if (s_len >= 4 && s_len == s_need)
            {
                if (CRC8(&s_buf[2], (uint8_t)(s_buf[2] + 2)) == s_buf[s_len - 1])
                {
                    uint8_t type = s_buf[3];
                    uint8_t *p = &s_buf[4];

                    if (type == TYPE_TARGET && s_buf[2] == 4)
                    {
                        g_target_x = (int16_t)(p[0] | (p[1] << 8));
                        g_target_y = (int16_t)(p[2] | (p[3] << 8));
                        g_target_ready = 1;
                    }
                    else if (type == TYPE_STOP)
                    {
                        g_stop_flag = 1;
                    }
                    else if (type == TYPE_SPIN && s_buf[2] == 2)
                    {
                        g_spin_deg = (int16_t)(p[0] | (p[1] << 8));
                        g_spin_flag = 1;
                    }
                    else if (type == TYPE_STRAIGHT && s_buf[2] == 4)
                    {
                        g_straight_dist  = (int16_t)(p[0] | (p[1] << 8));
                        g_straight_speed = (int16_t)(p[2] | (p[3] << 8));
                        g_straight_flag  = 1;
                    }
                    else if (type == TYPE_DRIVE && s_buf[2] == 4)
                    {
                        g_manual_vl = (int16_t)(p[0] | (p[1] << 8));
                        g_manual_vr = (int16_t)(p[2] | (p[3] << 8));
                        g_manual_beat++;
                    }
                    g_rx_frames++;
                }
                s_len = 0;
                s_need = 0;
            }
        }
    }
}
