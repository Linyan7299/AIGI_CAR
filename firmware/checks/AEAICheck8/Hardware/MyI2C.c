#include "stm32f10x.h"
#include "Delay.h"

/*--------------------------------------------------------------
 * 寮曡剼閰嶇疆鍖猴細鎹㈠紩鑴氬彧鏀硅繖 4 琛? * 娉ㄦ剰锛歋CL/SDA 蹇呴』閰嶄笂鎷夌數闃汇€侴Y-521 妯″潡鏉夸笂鑷甫涓婃媺锛? *       鎵€浠ヨ繖閲岀敤"寮€婕忚緭鍑?鍗冲彲锛屼笉闇€瑕佸鎺ャ€? *------------------------------------------------------------*/
#define MYI2C_GPIO        GPIOB
#define MYI2C_GPIO_CLK    RCC_APB2Periph_GPIOB
#define MYI2C_SCL_PIN     GPIO_Pin_10
#define MYI2C_SDA_PIN     GPIO_Pin_11

/* 鍗婂懆鏈熷欢鏃讹細3us 绾︾瓑浜?110kHz 鐨勪綅閫熺巼銆? * 浠诲姟 3 鐢ㄧ殑鏄?10us锛?3kHz锛夛紝閭ｆ椂鐨勮鍙栧彧瑕?14 瀛楄妭锛屾參鐐规棤鎵€璋擄紱
 * 浠诲姟 4 鎺ヤ笂 DMP 鍚庯紝姣忔 dmp_read_fifo() 瑕佽 FIFO 鍖呭ご + 涓€鏁村寘鍥涘厓鏁帮紝
 * 20 澶氬瓧鑺傛寜 33kHz 绠楄 5ms 浠ヤ笂锛屼細鎶?100Hz 鐨勫惊鐜洿鎺ュ崰婊°€? * MPU6050 鏀寔 400kHz锛?10kHz 瀹屽叏鍦ㄨ鏍煎唴銆?*/
#define MYI2C_DELAY()     Delay_us(5)

/*--------------------------------------------------------------
 * 涓変釜搴曞眰"浣嶆搷浣?
 * 涓轰粈涔?SDA 鐢ㄥ紑婕忚緭鍑猴紵鍥犱负 SDA 鏄弻鍚戠嚎锛氫富鏈哄彂鏁版嵁鏃惰緭鍑猴紝
 * 鏀舵暟鎹?鏀跺簲绛旀椂瑕佸厛"鏉惧紑"锛堣緭鍑?1 鐢卞閮ㄤ笂鎷夋媺楂橈級锛屽啀鍘昏杈撳叆銆? *------------------------------------------------------------*/
static void MyI2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_GPIO, MYI2C_SCL_PIN, (BitAction)BitValue);
	MYI2C_DELAY();
}

static void MyI2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_GPIO, MYI2C_SDA_PIN, (BitAction)BitValue);
	MYI2C_DELAY();
}

static uint8_t MyI2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(MYI2C_GPIO, MYI2C_SDA_PIN);
	MYI2C_DELAY();
	return BitValue;
}

/*--------------------------------------------------------------
 * 鍒濆鍖栵細涓や釜鑴氶兘閰嶆垚寮€婕忚緭鍑猴紝鐒跺悗閮界疆 1锛堥噴鏀炬€荤嚎锛岀┖闂叉€侊級
 *------------------------------------------------------------*/
void MyI2C_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(MYI2C_GPIO_CLK, ENABLE);

	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;   /* 寮€婕忚緭鍑?*/
	GPIO_InitStructure.GPIO_Pin   = MYI2C_SCL_PIN | MYI2C_SDA_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MYI2C_GPIO, &GPIO_InitStructure);

	GPIO_SetBits(MYI2C_GPIO, MYI2C_SCL_PIN | MYI2C_SDA_PIN);
}

/*--------------------------------------------------------------
 * 璧峰鏉′欢 S锛氭€荤嚎绌洪棽(SCL=1,SDA=1) 鈫?SDA 鎷変綆 鈫?SCL 鎷変綆
 * 鍏抽敭鐐癸細SDA 涓嬮檷娌垮繀椤诲彂鐢熷湪 SCL 涓洪珮鐢靛钩鐨勬椂鍊欙紝浠庢満鎵嶇煡閬?寮€濮嬩簡"
 *------------------------------------------------------------*/
void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(0);      /* 楂樼數骞虫湡闂达紝SDA 涓嬮檷娌?= 璧峰 */
	MyI2C_W_SCL(0);      /* 鎷変綆 SCL锛屽噯澶囬€佺 1 浣?*/
}

/*--------------------------------------------------------------
 * 鍋滄鏉′欢 P锛歋CL 鎷夐珮 鈫?SDA 鐢变綆鍙橀珮锛堜笂鍗囨部锛? *------------------------------------------------------------*/
void MyI2C_Stop(void)
{
	MyI2C_W_SDA(0);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(1);      /* 楂樼數骞虫湡闂达紝SDA 涓婂崌娌?= 鍋滄 */
}

/*--------------------------------------------------------------
 * 鍙?1 瀛楄妭锛氶珮浣嶅厛琛岋紝SCL 浣庢椂鏀?SDA锛孲CL 楂樻椂浠庢満閲囨牱
 * 鎵€浠ラ『搴忔槸锛氬厛鎽嗗ソ鏁版嵁 鈫?鎷夐珮 SCL锛堜粠鏈哄湪姝ゅ埢璇伙級鈫?鎷変綆 SCL
 *------------------------------------------------------------*/
void MyI2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		MyI2C_W_SDA(Byte & (0x80 >> i));        /* 鍙栧嚭绗?i 浣嶏紙浠庢渶楂樹綅寮€濮嬶級 */
		MyI2C_W_SCL(1);
		MyI2C_W_SCL(0);
	}
}

/*--------------------------------------------------------------
 * 鏀?1 瀛楄妭锛氫富鏈哄厛鎶?SDA 閲婃斁(鍐?1)锛屽啀鎷夐珮 SCL 璇讳粠鏈虹殑浣? *------------------------------------------------------------*/
uint8_t MyI2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	MyI2C_W_SDA(1);                             /* 閲婃斁 SDA锛屼氦缁欎粠鏈洪┍鍔?*/
	for (i = 0; i < 8; i++)
	{
		MyI2C_W_SCL(1);
		if (MyI2C_R_SDA() == 1) { Byte |= (0x80 >> i); }
		MyI2C_W_SCL(0);
	}
	return Byte;
}

/*--------------------------------------------------------------
 * 涓绘満鍙戝簲绛旓細绗?9 涓椂閽燂紝SDA=0 琛ㄧず ACK锛孲DA=1 琛ㄧず NACK
 *------------------------------------------------------------*/
void MyI2C_SendAck(uint8_t AckBit)
{
	MyI2C_W_SDA(AckBit);
	MyI2C_W_SCL(1);
	MyI2C_W_SCL(0);
}

/*--------------------------------------------------------------
 * 涓绘満鏀跺簲绛旓細閲婃斁 SDA锛岀 9 涓椂閽熻鍥炴潵
 * 杩斿洖 0 = 浠庢満 ACK锛堣鏄庡湴鍧€/鏁版嵁琚敹鍒颁簡锛? * 杩斿洖 1 = 浠庢満 NACK锛堝湴鍧€閿欎簡 / 鍣ㄤ欢娌℃帴涓?/ 鍣ㄤ欢蹇欙級
 *------------------------------------------------------------*/
uint8_t MyI2C_ReceiveAck(void)
{
	uint8_t AckBit;
	MyI2C_W_SDA(1);                             /* 閲婃斁 SDA */
	MyI2C_W_SCL(1);
	AckBit = MyI2C_R_SDA();
	MyI2C_W_SCL(0);
	return AckBit;
}
