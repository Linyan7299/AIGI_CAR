#include "stm32f10x.h"
#include "MyI2C.h"
#include "MPU6050.h"

/*--------------------------------------------------------------
 * 写一个寄存器
 * 时序：S → 0xD0(W) → ACK → 寄存器地址 → ACK → 数据 → ACK → P
 *------------------------------------------------------------*/
static void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);      /* 从机地址 + 写 */
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);           /* 要写哪个寄存器 */
	MyI2C_ReceiveAck();
	MyI2C_SendByte(Data);                 /* 写进去的值 */
	MyI2C_ReceiveAck();
	MyI2C_Stop();
}

/*--------------------------------------------------------------
 * 读一个寄存器
 * 时序：S → 0xD0(W) → ACK → 寄存器地址 → ACK
 *       → Sr(重复起始) → 0xD1(R) → ACK → 读 1 字节 → NACK → P
 *
 * 为什么必须"先写地址、再重复起始"？
 * 因为 I2C 从机内部有一个"地址指针"，你只能先把它拨到目标寄存器，
 * 然后在同一帧里重新起始切到读方向，从机才会把该寄存器的值吐出来。
 * 中途若发 Stop，从机状态机复位，指针也就白拨了。
 *------------------------------------------------------------*/
static uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);      /* 0xD0：写方向，先拨地址指针 */
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);
	MyI2C_ReceiveAck();

	MyI2C_Start();                        /* 重复起始，不释放总线 */
	MyI2C_SendByte(MPU6050_ADDRESS | 0x01); /* 0xD1：读方向 */
	MyI2C_ReceiveAck();
	Data = MyI2C_ReceiveByte();
	MyI2C_SendAck(1);                     /* 只读 1 字节，最后要给 NACK */
	MyI2C_Stop();

	return Data;
}

/*--------------------------------------------------------------
 * 初始化：先初始化 I2C，再按数据手册配置传感器
 * 返回值：0 = 正常，1 = 读不到芯片（先查 SCL/SDA 有没有接反、有没有上拉）
 *------------------------------------------------------------*/
uint8_t MPU6050_Init(void)
{
	MyI2C_Init();

	/* 1. 解除睡眠。PWR_MGMT_1 复位后 bit6=1（睡眠），不给它清零永远不出数据。
	 *    低 3 位 CLKSEL=001：选 X 轴陀螺 PLL 作时钟源，比内部 RC 稳 */
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);

	/* 2. 六轴全部不待机（复位值就是 0x00，写一遍求稳） */
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);

	/* 3. 采样率 = 1kHz / (1 + SMPLRT_DIV)
	 *    这里 4 -> 200Hz，正好给我们 5ms 一次的读取节奏留余量 */
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x04);

	/* 4. 数字低通滤波 DLPF_CFG=3：加速度 44Hz、陀螺 42Hz
	 *    滤掉手抖和电机振动的高频噪声；数值越大越平滑但延迟越大 */
	MPU6050_WriteReg(MPU6050_CONFIG, 0x03);

	/* 5. 陀螺量程 ±2000°/s（FS_SEL=3，即 bit4:3 = 11 -> 0x18） */
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, MPU6050_GYRO_FS_2000);

	/* 6. 加速度量程 ±2g（AFS_SEL=0） */
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, MPU6050_ACCEL_FS_2G);

	/* 7. 读 WHO_AM_I 自检：
	 *    0x68 = 正品 MPU6050
	 *    0x70 = MPU6500（很多廉价 GY-521 模块实际焊的是这颗）
	 *    两个都认，屏幕上会显示真实 ID，方便你判断手上是哪一颗 */
	if (MPU6050_GetID() == 0x68 || MPU6050_GetID() == 0x70) { return 0; }
	return 1;
}

/*--------------------------------------------------------------
 * 读身份寄存器（0x75），正常返回 0x68
 *------------------------------------------------------------*/
uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

/*--------------------------------------------------------------
 * 江协原版写法：6 个轴分别读，每个轴读高字节 + 低字节 = 12 次总线访问
 * 优点：直观，每一步都能单独打断点；缺点：慢（一次 6 个轴约 5~8ms）
 *------------------------------------------------------------*/
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t DataH, DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 1);
	*AccX = (DataH << 8) | DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 2);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 3);
	*AccY = (DataH << 8) | DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 4);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 5);
	*AccZ = (DataH << 8) | DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 8);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 9);
	*GyroX = (DataH << 8) | DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 10);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 11);
	*GyroY = (DataH << 8) | DataL;

	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 12);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 13);
	*GyroZ = (DataH << 8) | DataL;
}

/*--------------------------------------------------------------
 * 进阶写法：一次连续读 14 字节
 * 位置从 0x3B 开始依次是：AXH AXL AYH AYL AZH AZL TH TL GXH GXL GYH GYL GZH GZL
 * 从机每回一字节，地址指针自动 +1，所以主机只需要连续收，
 * 前 13 个字节回 ACK，最后 1 个回 NACK，然后 Stop。
 * 好处：整段数据是"同一时刻"的快照，不会因为分 12 次读而错位；
 *       而且省掉 11 次起始/停止，快了近 10 倍，任务 4/5 用这个。
 *------------------------------------------------------------*/
void MPU6050_GetDataBurst(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                          int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Buf[14];
	uint8_t i;

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);          /* 写方向，拨指针到 0x3B */
	MyI2C_ReceiveAck();
	MyI2C_SendByte(MPU6050_ACCEL_XOUT_H);
	MyI2C_ReceiveAck();

	MyI2C_Start();                            /* 重复起始，切读方向 */
	MyI2C_SendByte(MPU6050_ADDRESS | 0x01);
	MyI2C_ReceiveAck();

	for (i = 0; i < 14; i++)
	{
		Buf[i] = MyI2C_ReceiveByte();
		MyI2C_SendAck(i == 13 ? 1 : 0);       /* 最后一个给 NACK，告诉从机"别发了" */
	}
	MyI2C_Stop();

	*AccX  = (int16_t)((Buf[0]  << 8) | Buf[1]);
	*AccY  = (int16_t)((Buf[2]  << 8) | Buf[3]);
	*AccZ  = (int16_t)((Buf[4]  << 8) | Buf[5]);
	*GyroX = (int16_t)((Buf[8]  << 8) | Buf[9]);
	*GyroY = (int16_t)((Buf[10] << 8) | Buf[11]);
	*GyroZ = (int16_t)((Buf[12] << 8) | Buf[13]);
}

/*--------------------------------------------------------------
 * 温度原始值（0x41/0x42）
 * 换算公式（数据手册）：T(℃) = raw / 340.0 + 36.53
 *------------------------------------------------------------*/
int16_t MPU6050_GetTempRaw(void)
{
	uint8_t DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 6);
	uint8_t DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H + 7);
	return (int16_t)((DataH << 8) | DataL);
}
