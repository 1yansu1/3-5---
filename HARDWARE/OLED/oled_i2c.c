#include "oled_i2c.h"
#include "oled_i2c_font.h"
//////////////////////////////////////////////////////////////////////////////////

//STM32F407VET6工程
//OLED 四针驱动（SSD1306，4 针，软件模拟 I2C）
//接线：SCL=PA11  SDA=PA12  换引脚请改 oled_i2c.h

//////////////////////////////////////////////////////////////////////////////////

/**
  * 每个 SCL 电平翻转之后插多少个空操作，默认 20（约 260kHz）。
  *
  * 【为什么要留这个开关】
  * 这是软件模拟的 I2C，靠 GPIO 翻转凑时序，没有硬件外设限速。
  * 同一段代码在原来的 F103（72MHz）上跑得好好的，挪到这颗 168MHz 的
  * F407 上，时序快了 2 倍多，实测通常会超出 SSD1306 手册标的 400kHz
  * 上限——大多数模块能扛住，但也有少数会花屏、缺字、或者干脆全黑。
  * 遇到这种情况就把这里往上加（20 已经留了余量，再不行试 100），速度就压回 400kHz 以内了
  * （代价是刷满一屏从十几毫秒变成几十毫秒，只刷状态的话感觉不出来）。
  *
  * 平时不要动它。改大只会更慢、更稳，不会烧东西。
  */
/* 【2026-09-23 排查"上电不亮"时改的】默认值从 0 改成了 20。
   0 是"全速"：按 GPIO_WriteBit 每次调用约 30 个周期估算，168MHz 下
   SCL 大约 1.5MHz，比 SSD1306 手册写的 400kHz 上限快 4 倍；而原
   F103 工程 72MHz 下同样写法只有约 650kHz。也就是说移植过来以后
   这条总线是变快了的，所以先把速度压到 260kHz 左右再点。
   稳定以后想快就往下调：20 约 260kHz / 0 全速约 1.5MHz /
   100 约 60kHz。数字都是估的不是实测，心里有个数就行。 */
#define OLED_IIC_DELAY_NOP		20

#if (OLED_IIC_DELAY_NOP > 0)
static void OLED_IIC_Delay(void)
{
	volatile u32 n = OLED_IIC_DELAY_NOP;
	while (n--) { }
}
#define OLED_IIC_DELAY()		OLED_IIC_Delay()
#else
#define OLED_IIC_DELAY()
#endif

/**
  * 引脚初始化：两根线都配成「开漏输出 + 内部上拉」。
  *
  * 为什么必须开漏：I2C 是「线与」总线，任何设备都只能把线拉低，不能拉高。
  * 如果配成推挽输出，模块那边想拉低、这边想拉高，两个管子直接对顶，
  * 大电流长期对着干会伤 IO。开漏就正常了。
  * 为什么上拉：开漏自己不能输出高电平，高电平全靠上拉电阻给。
  * 有些 OLED 模块板上自带上拉电阻，那这里的内部上拉（几十 k，比较弱）
  * 也不碍事，双保险。真遇到长线干扰导致通信不稳，就在模块和单片机
  * 之间外挂一对 4.7k 上拉到 3.3V，比内部上拉强得多。
  */
static void OLED_IIC_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_AHB1PeriphClockCmd(OLED_IIC_GPIO_CLK, ENABLE);		//使能 OLED 所在端口的时钟

	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;			//普通输出模式
	GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;			//开漏输出
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		//50MHz
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;			//上拉
	GPIO_InitStructure.GPIO_Pin   = OLED_IIC_GPIO_PINS;		//SCL + SDA
	GPIO_Init(OLED_IIC_GPIO_PORT, &GPIO_InitStructure);		//初始化

	OLED_IIC_W_SCL(1);										//空闲状态两根线都是高
	OLED_IIC_W_SDA(1);
}

/**
  * I2C 开始：SCL 高电平期间，SDA 由高变低，就是起始信号。
  * 顺带说明：下面几个函数里不做任何延时，因为 GPIO 翻转本身加上
  * 函数调用开销，在 168MHz 下就已经把时钟压在几百 kHz 了。
  */
static void OLED_IIC_Start(void)
{
	OLED_IIC_W_SDA(1);
	OLED_IIC_W_SCL(1);
	OLED_IIC_DELAY();
	OLED_IIC_W_SDA(0);
	OLED_IIC_DELAY();
	OLED_IIC_W_SCL(0);
	OLED_IIC_DELAY();
}

/**
  * I2C 停止：SCL 高电平期间，SDA 由低变高，就是停止信号。
  */
static void OLED_IIC_Stop(void)
{
	OLED_IIC_W_SDA(0);
	OLED_IIC_DELAY();
	OLED_IIC_W_SCL(1);
	OLED_IIC_DELAY();
	OLED_IIC_W_SDA(1);
	OLED_IIC_DELAY();
}

/**
  * I2C 发送一个字节，高位先发。
  *
  * 发完 8 个数据位还有第 9 个时钟，从机就在这个时钟里把 SDA 拉低表示
  * "我收到了"。所以这里必须先把 SDA 松开（写 1），再去读它那个电平：
  *     返回 0 = 从机应答了（ACK）
  *     返回 1 = 没应答（NACK）
  *
  * 【为什么签名从 void 改成 u8】
  *   原来的写法不看应答，写完就走，屏到底接没接上根本不知道，表现出来
  *   就是"一片黑，也不知道错在哪一步"。现在把应答位带出来，
  *   OLED_IIC_Probe() 拿它做上电自检，main.c 就可以用 LED2 说清楚到底是
  *   "总线不通"挡住，还是"总线通着但没显示出东西"——这两个的排查方向
  *   完全不一样，所以这个返回值比省一个字节重要得多。
  *   没应答时 WriteCommand / WriteData 照旧不管（返回值丢掉），
  *   所以只影响自检，不影响原来的显示逻辑。
  *
  * 【开漏输出还能读电平吗】
  *   能。STM32 的输入通路一直挂在引脚上，ODR 写 1 就是松开总线，
  *   这时读 IDR 得到的就是引脚上的真实电平，不用来回切输入输出模式。
  */
static u8 OLED_IIC_SendByte(u8 Byte)
{
	u8 i;
	u8 ack;

	for (i = 0; i < 8; i++)
	{
		OLED_IIC_W_SDA(!!(Byte & (0x80 >> i)));		//先摆数据，再抬时钟
		OLED_IIC_DELAY();
		OLED_IIC_W_SCL(1);
		OLED_IIC_DELAY();
		OLED_IIC_W_SCL(0);
		OLED_IIC_DELAY();
	}

	OLED_IIC_W_SDA(1);		//松开 SDA，从机才有机会把它拉低表示应答
	OLED_IIC_DELAY();
	OLED_IIC_W_SCL(1);		//第 9 个时钟：应答位
	OLED_IIC_DELAY();
	ack = GPIO_ReadInputDataBit(OLED_IIC_GPIO_PORT, OLED_IIC_SDA_PIN) ? 1 : 0;
	OLED_IIC_W_SCL(0);
	OLED_IIC_DELAY();

	return ack;				//0 = ACK，1 = NACK
}

/**
  * 写命令。0x00 是 SSD1306 约定的"下一个字节当命令"。
  */
static void OLED_IIC_WriteCommand(u8 Command)
{
	OLED_IIC_Start();
	OLED_IIC_SendByte(OLED_IIC_ADDR);
	OLED_IIC_SendByte(0x00);
	OLED_IIC_SendByte(Command);
	OLED_IIC_Stop();
}

/**
  * 写数据。0x40 是 SSD1306 约定的"下一个字节当显存数据"。
  */
static void OLED_IIC_WriteData(u8 Data)
{
	OLED_IIC_Start();
	OLED_IIC_SendByte(OLED_IIC_ADDR);
	OLED_IIC_SendByte(0x40);
	OLED_IIC_SendByte(Data);
	OLED_IIC_Stop();
}

/**
  * 探测总线上有没有器件应答：只发一个从机地址，然后看第 9 个时钟。
  *
  *     @return 0 = 从机应答了（OLED 挂在总线上，地址也对）
  *             1 = 没人应答（线没接好 / VCC 没上电 / 地址不是 0x78 /
  *                 上拉太弱）
  *
  * 【怎么用】
  *   1) main.c 上电初始化以后调一次，结果用 LED2 表示出来：
  *        长亮 1 秒 = 没人应答。
  *      这一下就把问题切成两半：
  *        有应答 -> 总线是好的，黑屏要往初始化序列 / 对比度 / 速度上找；
  *        没应答 -> 先别改代码，去量线、量 VCC，看引脚到底接在哪。
  *   2) 手边没有示波器之前，也可以先调它确认"到底通没通"。
  */
u8 OLED_IIC_Probe(void)
{
	u8 ack;

	OLED_IIC_Start();
	ack = OLED_IIC_SendByte(OLED_IIC_ADDR);
	OLED_IIC_Stop();

	return ack;				//0 = 有应答
}

/**
  * 设置光标位置。注意 SSD1306 的显存是「页」组织的：8 个点算一页，
  * 所以这里的 Y 是页号（0~7）不是像素行号，一个 8x16 的字符要占
  * 上下两页，OLED_IIC_ShowChar 里面就是因此分两次写的。
  * @param Y 页号，0~7（上层用行 1~4 表示，内部换算）
  * @param X 列号，0~127，像素单位
  */
static void OLED_IIC_SetCursor(u8 Y, u8 X)
{
	OLED_IIC_WriteCommand(0xB0 | Y);					//设置页地址
	OLED_IIC_WriteCommand(0x10 | ((X & 0xF0) >> 4));	//设置列地址高 4 位
	OLED_IIC_WriteCommand(0x00 | (X & 0x0F));			//设置列地址低 4 位
}

/**
  * 清屏。把 8 页全部写成 0。
  * 【注意】一页 128 字节 = 128 次 I2C 事务，8 页就是 1024 次，比较慢。
  * 别在循环里频繁调用（尤其是主循环里），开机初始化时调一次就够了。
  */
void OLED_IIC_Clear(void)
{
	u8 i, j;
	for (j = 0; j < 8; j++)
	{
		OLED_IIC_SetCursor(j, 0);
		for (i = 0; i < 128; i++)
		{
			OLED_IIC_WriteData(0x00);
		}
	}
}

/**
  * 连续写一串字符（内部函数，长度由调用者给，不要求 '\0' 结尾）。
  *
  * 【为什么快】SSD1306 写数据时列地址会自动 +1，所以一页里可以
  * "设一次光标，然后连着写 8 x len 个字节"。原来的 ShowString 是
  * 每个字符都重新 SetCursor（每写一个字节还各来一次 Start/Stop），
  * 一个 16 字的整行要 500 多次 I2C 事务；这里只要 2 次 SetCursor
  * 加 256 个数据字节，同样的屏刷新快 2~3 倍。
  *
  * @param Line   行，1~4
  * @param Column 起始列，1~16
  * @param buf    字符缓冲（可以是栈上的临时数组）
  * @param len    要写的字符数，超出屏右边会自动截断
  */
static void OLED_IIC_ShowBuf(u8 Line, u8 Column, const char *buf, u8 len)
{
	u8 i, j;
	u8 c;

	if ((Line < 1) || (Line > 4))      return;		//行越界
	if ((Column < 1) || (Column > 16)) return;		//列越界
	if (len == 0)                      return;
	if ((u8)(Column + len - 1) > 16)
	{
		len = (u8)(16 - Column + 1);				//写满 16 列就停，别出屏
	}

	//上半页：前 8 个字节
	OLED_IIC_SetCursor((u8)((Line - 1) * 2), (u8)((Column - 1) * 8));
	for (i = 0; i < len; i++)
	{
		c = (u8)buf[i];
		if ((c < ' ') || (c > '~')) { c = ' '; }	//字库里没有的字符当空格
		for (j = 0; j < 8; j++)
		{
			OLED_IIC_WriteData(OLED_IIC_F8x16[c - ' '][j]);
		}
	}

	//下半页：后 8 个字节
	OLED_IIC_SetCursor((u8)((Line - 1) * 2 + 1), (u8)((Column - 1) * 8));
	for (i = 0; i < len; i++)
	{
		c = (u8)buf[i];
		if ((c < ' ') || (c > '~')) { c = ' '; }
		for (j = 8; j < 16; j++)
		{
			OLED_IIC_WriteData(OLED_IIC_F8x16[c - ' '][j]);
		}
	}
}

/**
  * 显示一个字符。
  * @param Line   行位置，1~4
  * @param Column 列位置，1~16
  * @param Char   要显示的字符，ASCII 可见字符（空格 ~ 波浪号）
  *
  * 范围检查和字符过滤都在 OLED_IIC_ShowBuf() 里，这里直接复用，
  * 免得单字符和整行两种路径的边界处理各写一套。
  */
void OLED_IIC_ShowChar(u8 Line, u8 Column, char Char)
{
	OLED_IIC_ShowBuf(Line, Column, &Char, 1U);
}

/**
  * 显示字符串。
  * @param Line   起始行，1~4
  * @param Column 起始列，1~16
  * @param String 字符串，只能是 ASCII 可见字符（全角汉字显示不出来，
  *               字库里没有汉字，传汉字进来会按空格处理）
  *
  * 写满 16 列就停下来（ShowBuf 里截断）。原版是无限的，
  * 字符串一长就会从屏右边写出去（写出去的内容会绕回屏幕左边，看起来像花屏）。
  * 另外：想擦掉旧的字符就写空格，空格在字库里是 16 个 0，正好把那一格清干净。
  */
void OLED_IIC_ShowString(u8 Line, u8 Column, const char *String)
{
	u8 len = 0U;

	if (String == 0) { return; }

	while ((String[len] != '\0') && (len < 16U))
	{
		len++;
	}

	OLED_IIC_ShowBuf(Line, Column, String, len);
}

/**
  * 求 X 的 Y 次方。给下面几个显示数字的函数拆分每一位用的。
  */
static u32 OLED_IIC_Pow(u32 X, u32 Y)
{
	u32 Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

/**
  * 显示无符号十进制数（定长，不足的高位补 0）。
  * @param Number 要显示的数，0 ~ 4294967295
  * @param Length 显示几位，1~10
  * 例：OLED_IIC_ShowNum(2, 5, 500, 5) -> 屏幕上出现 "00500"
  *
  * 【为什么建议用定长】这套驱动只覆盖写、不清屏，如果同一个位置
  * 先显示 "12345" 再显示 "123"，后两位会留着旧的 "45" 变成 "12345" 的残影。
  * 用定长 Length 每次都写满同样多格，就不会有残影。
  */
void OLED_IIC_ShowNum(u8 Line, u8 Column, u32 Number, u8 Length)
{
	char buf[10];
	u8 i;

	if (Length == 0U)  { return; }
	if (Length > 10U)  { Length = 10U; }		//u32 最多 10 位

	for (i = 0; i < Length; i++)
	{
		buf[i] = (char)(Number / OLED_IIC_Pow(10, Length - i - 1) % 10 + '0');
	}

	OLED_IIC_ShowBuf(Line, Column, buf, Length);
}

/**
  * 显示有符号十进制数（定长）。正数会多显示一个 '+' 号，所以
  * 实际占的格数是 Length + 1 格，排版的候留够位置。
  * @param Number 要显示的数，-2147483648 ~ 2147483647
  * @param Length 数字部分的位数，1~10
  * 例：OLED_IIC_ShowSignedNum(3, 5, -123, 3) -> "-123"
  */
void OLED_IIC_ShowSignedNum(u8 Line, u8 Column, int Number, u8 Length)
{
	char buf[11];		//1 位符号 + 最多 10 位数字
	u8 i;
	u8 len = 0U;
	u32 Number1;

	if (Number >= 0)
	{
		buf[len++] = '+';
		Number1 = (u32)Number;
	}
	else
	{
		buf[len++] = '-';
		Number1 = 0u - (u32)Number;		//先转无符号再取负，这样 -2147483648 也不会溢出
	}

	if (Length > 10U) { Length = 10U; }

	for (i = 0; i < Length; i++)
	{
		buf[len++] = (char)(Number1 / OLED_IIC_Pow(10, Length - i - 1) % 10 + '0');
	}

	OLED_IIC_ShowBuf(Line, Column, buf, len);
}

/**
  * 显示十六进制数（定长，用大写字母 A~F）。
  * @param Number 0 ~ 0xFFFFFFFF
  * @param Length 显示几位，1~8
  */
void OLED_IIC_ShowHexNum(u8 Line, u8 Column, u32 Number, u8 Length)
{
	char buf[8];
	u8 i, SingleNumber;

	if (Length == 0U) { return; }
	if (Length > 8U)  { Length = 8U; }		//u32 最多 8 位十六进制

	for (i = 0; i < Length; i++)
	{
		SingleNumber = Number / OLED_IIC_Pow(16, Length - i - 1) % 16;
		if (SingleNumber < 10)
		{
			buf[i] = (char)(SingleNumber + '0');
		}
		else
		{
			buf[i] = (char)(SingleNumber - 10 + 'A');
		}
	}

	OLED_IIC_ShowBuf(Line, Column, buf, Length);
}

/**
  * 显示二进制数（定长）。
  * @param Number 0 ~ 0xFFFF
  * @param Length 显示几位，1~16
  */
void OLED_IIC_ShowBinNum(u8 Line, u8 Column, u32 Number, u8 Length)
{
	char buf[16];
	u8 i;

	if (Length == 0U) { return; }
	if (Length > 16U) { Length = 16U; }		//一行最多 16 列

	for (i = 0; i < Length; i++)
	{
		buf[i] = (char)(Number / OLED_IIC_Pow(2, Length - i - 1) % 2 + '0');
	}

	OLED_IIC_ShowBuf(Line, Column, buf, Length);
}

/**
  * 显示「有 1 位小数的有符号数」，固定占 Width 个字符格，不足左边补空格。
  *
  * @param Line   行，1~4
  * @param Column 起始列，1~16
  * @param val_x10 真实值乘以 10 之后的整数。比如要显示 -12.3 度就传 -123。
  *                （为什么不直接传 float：这工程显示的都是「角度 / 圈数」，
  *                  在调用处乘 10 取整一句就够了，比在驱动里引 <stdio.h>
  *                  的 %f 更省 Flash，也不会因为浮点打印拖慢速度。）
  * @param Width  固定占几格，1~12。位数不够时左边补空格。
  *
  * 例：
  *   OLED_IIC_ShowFix1(3, 5, -123, 6)  ->  " -12.3"  共 6 格（含前导空格）
  *   OLED_IIC_ShowFix1(3, 5,   12, 6)  ->  "  +1.2"
  *   OLED_IIC_ShowFix1(4, 5,    0, 6)  ->  "  +0.0"
  *
  * 这个函数算这套驱动里唯一"新造"的（原工程只有 ShowSignedNum，没有小数点），
  * 是为了显示圈数和丢步角度，main.c 的状态界面在用。
  */
void OLED_IIC_ShowFix1(u8 Line, u8 Column, int val_x10, u8 Width)
{
	char buf[14];
	char out[12];
	u8   len = 0;
	u8   i;
	u8   pad;
	u32  v;
	u8   neg = 0;

	if (val_x10 < 0)
	{
		neg = 1;
		v = 0u - (u32)val_x10;			//先转无符号再取负，-2147483648 也不会溢出
	}
	else
	{
		v = (u32)val_x10;
	}

	//先把小数点后面那一位和整数部分拆出来（此时 buf 里是低位在前）
	buf[len++] = (char)('0' + (u8)(v % 10));		//小数点后一位
	buf[len++] = '.';
	v /= 10;
	do
	{
		buf[len++] = (char)('0' + (u8)(v % 10));
		v /= 10;
	} while ((v != 0) && (len < 11));
	buf[len++] = neg ? '-' : '+';					//正数也显 + 号，这样定宽排版才不会左右跳

	//反转成高位在前（也就是从左到右的书写顺序）
	for (i = 0; i < (u8)(len / 2); i++)
	{
		char t = buf[i];
		buf[i] = buf[len - 1 - i];
		buf[len - 1 - i] = t;
	}

	if (Width == 0)  Width = 1;
	if (Width > 12)  Width = 12;

	//不足 Width 就左边补空格，拼成定宽字符串后一次写出去。
	//空格在字库里是全 0，正好把那一格擦干净，
	//所以这个函数既能显示新值，也能顺手擦掉上一次留下的旧字符。
	if (Width <= len)
	{
		OLED_IIC_ShowBuf(Line, Column, buf, len);
	}
	else
	{
		pad = (u8)(Width - len);
		for (i = 0; i < pad; i++)
		{
			out[i] = ' ';
		}
		for (i = 0; i < len; i++)
		{
			out[pad + i] = buf[i];
		}
		OLED_IIC_ShowBuf(Line, Column, out, Width);
	}
}

/**
  * OLED 初始化。上电初始化序列原样保留（这是 SSD1306 的通用序列，
  * 七针那套用的也是同一套命令，只有最后「设置充电泵」那一项在两边都
  * 打开了，说明模块是自带升压的，VCC 只给 3.3V 也能亮）。
  *
  * 上电延时用空循环硬等，不依赖 delay.c——这样就算这个函数被放在
  * delay_init() 之前调用也不会出事。
  * 1000*1000 次空循环在 168MHz 下大概 20~30ms，够 SSD1306 内部的
  * 复位电路稳定了。（原来 F103 72MHz 下同样代码约等 40ms，更宽松。）
  */
void OLED_IIC_Init(void)
{
	volatile u32 i, j;		//不加 volatile，一开优化这段空循环会被整段删掉

	for (i = 0; i < 1000; i++)			//上电延时
	{
		for (j = 0; j < 1000; j++) { }
	}

	OLED_IIC_GPIO_Init();				//端口初始化

	OLED_IIC_WriteCommand(0xAE);	//关闭显示

	OLED_IIC_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
	OLED_IIC_WriteCommand(0x80);

	OLED_IIC_WriteCommand(0xA8);	//设置多路复用率
	OLED_IIC_WriteCommand(0x3F);

	OLED_IIC_WriteCommand(0xD3);	//设置显示偏移
	OLED_IIC_WriteCommand(0x00);

	OLED_IIC_WriteCommand(0x40);	//设置显示开始行

	OLED_IIC_WriteCommand(0xA1);	//设置左右方向，0xA1正常 0xA0左右反置

	OLED_IIC_WriteCommand(0xC8);	//设置上下方向，0xC8正常 0xC0上下反置

	OLED_IIC_WriteCommand(0xDA);	//设置COM引脚硬件配置
	OLED_IIC_WriteCommand(0x12);

	OLED_IIC_WriteCommand(0x81);	//设置对比度控制
	OLED_IIC_WriteCommand(0xCF);

	OLED_IIC_WriteCommand(0xD9);	//设置预充电周期
	OLED_IIC_WriteCommand(0xF1);

	OLED_IIC_WriteCommand(0xDB);	//设置VCOMH取消选择级别
	OLED_IIC_WriteCommand(0x30);

	OLED_IIC_WriteCommand(0xA4);	//设置整个显示打开/关闭

	OLED_IIC_WriteCommand(0xA6);	//设置正常/倒转显示

	OLED_IIC_WriteCommand(0x8D);	//设置充电泵
	OLED_IIC_WriteCommand(0x14);

	OLED_IIC_WriteCommand(0xAF);	//开启显示

	OLED_IIC_Clear();				//OLED清屏
}
