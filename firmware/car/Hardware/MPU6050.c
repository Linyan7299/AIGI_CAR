#include "stm32f10x.h"
#include "MyI2C.h"
#include "MPU6050.h"

static void MPU_WriteReg(uint8_t reg, uint8_t val)
{
    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(val);
    MyI2C_ReceiveAck();
    MyI2C_Stop();
}

static uint8_t MPU_ReadReg(uint8_t reg)
{
    uint8_t val;

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    MyI2C_ReceiveAck();

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR | 0x01);
    MyI2C_ReceiveAck();
    val = MyI2C_ReceiveByte();
    MyI2C_SendAck(1);
    MyI2C_Stop();

    return val;
}

static void MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    MyI2C_ReceiveAck();

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR | 0x01);
    MyI2C_ReceiveAck();
    for (i = 0; i < len; i++)
    {
        buf[i] = MyI2C_ReceiveByte();
        MyI2C_SendAck(i == (uint8_t)(len - 1));
    }
    MyI2C_Stop();
}

uint8_t MPU6050_GetID(void)
{
    return MPU_ReadReg(MPU6050_WHO_AM_I);
}

uint8_t MPU6050_Init(void)
{
    MyI2C_Init();

    MPU_WriteReg(MPU6050_PWR_MGMT_1, 0x01);      /* 退出休眠，PLL 时钟 */
    MPU_WriteReg(MPU6050_SMPLRT_DIV, 0x09);      /* 1kHz/(1+9) = 100Hz */
    MPU_WriteReg(MPU6050_CONFIG, 0x03);          /* DLPF 44Hz */
    MPU_WriteReg(MPU6050_GYRO_CONFIG, 0x18);     /* ±2000°/s */
    MPU_WriteReg(MPU6050_ACCEL_CONFIG, 0x00);    /* ±2g */

    return (MPU6050_GetID() == 0x68) ? 0 : 1;
}

void MPU6050_GetDataBurst(int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[14];

    MPU_ReadRegs(MPU6050_ACCEL_XOUT_H, buf, 14);

    *ax = (int16_t)((buf[0]  << 8) | buf[1]);
    *ay = (int16_t)((buf[2]  << 8) | buf[3]);
    *az = (int16_t)((buf[4]  << 8) | buf[5]);
    *gx = (int16_t)((buf[8]  << 8) | buf[9]);
    *gy = (int16_t)((buf[10] << 8) | buf[11]);
    *gz = (int16_t)((buf[12] << 8) | buf[13]);
}

void MPU6050_GetData(int16_t *ax, int16_t *ay, int16_t *az,
                     int16_t *gx, int16_t *gy, int16_t *gz)
{
    MPU6050_GetDataBurst(ax, ay, az, gx, gy, gz);
}
