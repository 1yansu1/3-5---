#ifndef __OLED_IIC_H
#define __OLED_IIC_H
#include "sys.h"
//////////////////////////////////////////////////////////////////////////////////

//STM32F407VET6工程
//OLED 四针驱动（SSD1306，4 针，软件模拟 I2C）

//////////////////////////////////////////////////////////////////////////////////
/**
  ******************************************************************************
  * @file    oled_i2c.h
  * @brief   0.96 寸 OLED（SSD1306，128x64，4 针）驱动，软件模拟 I2C
  ******************************************************************************
  * 一、接线（模块只有 4 个针，就这么简单）
  *   +---------------+-----------+---------------------------------+
  *   | OLED 模块丝印 | STM32     | 说明                            |
  *   +---------------+-----------+---------------------------------+
  *   | GND           | GND       | 和开发板共地                    |
  *   | VCC           | 3.3V      | 模块 3.3~5V 都行，接 3.3V       |
  *   | SCL           | PA11      | OLED_IIC_W_SCL  时钟            |
  *   | SDA           | PA12      | OLED_IIC_W_SDA  数据            |
  *   +---------------+-----------+---------------------------------+
  *   模块丝印也可能写 SCK/SDA 或 SCL/SDIN，都是同一回事：
  *   带 CLK/SCL/SCK 的那个是时钟，另一个是数据。
  *
  *   注意和七针那套（oled.c）的区别：七针是 SPI（CS/RES/DC/SCLK/SDIN 五根
  *   信号线），这套是 I2C（只有 SCL/SDA 两根信号线）。两块屏的驱动算法、
  *   命令初始化序列几乎一样，差别只在「怎么把字节送出去」。
  *
  * 二、为什么是 PA11 / PA12（软件模拟 I2C 的两个脚）
  *   这份代码原本是 F103 的工程，SCL/SDA 接在 PB8/PB9。这两个脚在这个
  *   F407 工程里都不能用：
  *     PB8  已经是《电机引脚定义表》里步进编码器的 PWM1（绝对角度）
  *     PB9  已经被第二路步进电机的 PWM 占了（TIM11_CH1）
  *   所以在空闲脚里重新挑，挑了 PA11/PA12：
  *     1) 不在《电机引脚定义表》里，也不在板载外设清单里；
  *     2) PA 口目前只占了步进的 PA8，空得很，PA11/PA12 紧挨着，接线方便；
  *     3) 这两个脚原本是 USB 的 DM/DP（还有 CAN1_RX/CAN1_TX 复用），
  *        本工程不用 USB、不用 CAN，当普通开漏 IO 一点问题没有；
  *     4) 唯一"损失"是放弃了 PA11 兼作 TIM1_CH4 的那点可能性——TIM1 的
  *        CH4 在 PE14 上本来就有，用不到 PA11，所以等于没损失。
  *   完整的三份禁用名单和空闲脚清单见工程根目录的《引脚分配表.txt》。
  *
  * 三、不占用任何外设
  *   SCL/SDA 是软件模拟出来的，没用硬件 I2C 外设（I2C1 在 PB6/PB7 和
  *   PB8/PB9 上，两个都被占了，本来也用不成）。所以这套 OLED 和步进、
  *   舵机、编码器之间没有任何外设级冲突，谁先初始化都行。
  *
  * 四、这套 API 和七针那套（oled.c）不一样，别记混
  *   七针那套是按像素坐标定位的：OLED_ShowString(0,16,"xx",16)，
  *   参数是 x,y 像素 + 字号，先在显存里画，最后要 OLED_Refresh_Gram() 刷屏。
  *
  *   这套是按「行、列」定位的，屏幕固定 4 行 x 16 列，每格一个 8x16 字符：
  *   OLED_IIC_ShowString(1, 3, "Hello");   // 第 1 行，从第 3 列开始
  *   行 Line  ：1 ~ 4
  *   列 Column：1 ~ 16
  *
  *   而且这套**没有显存、没有刷新函数**，每个字符直接通过 I2C 打到屏上。
  *   好处是改一个数字就只写那一格，不闪、不用刷屏；
  *   坏处是一次全屏（64 个字）要写 64x22 = 1400 多次 I2C 事务，比较慢，
  *   所以别在控制循环里高频全屏重画，只在状态变化时刷一次就够了
  *   （main.c 里的 Oled_ShowStatus 就是这么用的）。
  *
  *   【重要】函数名一律带 OLED_IIC_ 前缀。因为七针那套（oled.c）已经
  *   占用了 OLED_Init / OLED_Clear / OLED_ShowChar / OLED_ShowString /
  *   OLED_ShowNum 这些名字，两套一起加进工程编译会报「重复定义」。
  *   换句话说：带 OLED_IIC_ 的是这套四针的，不带的都是七针那套的。
  *
  * 五、函数列表
  *   OLED_IIC_Init()                                    初始化（含上电延时）
  *   OLED_IIC_Clear()                                   清屏
  *   OLED_IIC_ShowChar(Line,Column,'A')                 一个字符
  *   OLED_IIC_ShowString(Line,Column,"Hello")           字符串（只有 ASCII，没有汉字）
  *   OLED_IIC_ShowNum(Line,Column,12345,5)              无符号数，定长，不足补 0
  *   OLED_IIC_ShowSignedNum(Line,Column,-12345,5)       有符号数，自带 +/- 号
  *   OLED_IIC_ShowHexNum(Line,Column,0xAA55,4)          十六进制
  *   OLED_IIC_ShowBinNum(Line,Column,0xAA55,16)         二进制
  *   OLED_IIC_ShowFix1(Line,Column,val_x10,Width)       有符号 + 1 位小数，定宽
  *                                                      （val_x10 = 真实值 x10，
  *                                                        比如 -12.3 就传 -123）
  *   行/列都是从 1 开始数的，不是从 0。超范围会自动忽略，不会写花屏面。
  *
  * 六、点不亮怎么办
  *   1) 先量 VCC 是不是 3.3V、GND 有没有共地；
  *   2) 确认 SCL 接 PA11、SDA 接 PA12，两根接反了就是全黑（不会烧）；
  *   3) 上面都对还是黑屏/花屏，把下面 oled_i2c.c 里的 OLED_IIC_DELAY_NOP
  *      从 20（现在默认值）往上加到 100 再试（原因见那边的注释）；
  *   4) 有些模块是 0x7A 从机地址（不是 0x78），换一块屏试试，或者把
  *      oled_i2c.c 里的 OLED_IIC_ADDR 改掉。
  *   5) 上电后 LED2 先闪 2 下、紧接着长亮 1 秒，就是 I2C 总线没人应答
  *      （oled_i2c.c 里 OLED_IIC_Probe() 的自检没过）。这时屏幕上不会
  *      有字，也别急着改代码，按 1)~2) 把 VCC 和两根线量一遍，再看
  *      PA11 / PA12 是不是真的引到板子的排针上了。
  ******************************************************************************
  */

/*===================== OLED 引脚定义（只有改引脚才动这一段）=====================*/
#define OLED_IIC_SCL_PIN	GPIO_Pin_11
#define OLED_IIC_SDA_PIN	GPIO_Pin_12

#define OLED_IIC_GPIO_CLK	RCC_AHB1Periph_GPIOA
#define OLED_IIC_GPIO_PORT	GPIOA
#define OLED_IIC_GPIO_PINS	(GPIO_Pin_11 | GPIO_Pin_12)

/* 把引脚宏和「怎么翻转一个引脚」绑在一起，换端口只用改上面三行 */
#define OLED_IIC_W_SCL(x)	GPIO_WriteBit(OLED_IIC_GPIO_PORT, OLED_IIC_SCL_PIN, (BitAction)(x))
#define OLED_IIC_W_SDA(x)	GPIO_WriteBit(OLED_IIC_GPIO_PORT, OLED_IIC_SDA_PIN, (BitAction)(x))

/* SSD1306 的 I2C 从机地址（7 位地址 0x3C，左移一位加读写位 = 0x78） */
#define OLED_IIC_ADDR		0x78

/*===================== 对外函数 =====================*/
void OLED_IIC_Init(void);
void OLED_IIC_Clear(void);
u8   OLED_IIC_Probe(void);			//自检：0 = 从机有应答，1 = 没人应答

void OLED_IIC_ShowChar(u8 Line, u8 Column, char Char);
void OLED_IIC_ShowString(u8 Line, u8 Column, const char *String);
void OLED_IIC_ShowNum(u8 Line, u8 Column, u32 Number, u8 Length);
void OLED_IIC_ShowSignedNum(u8 Line, u8 Column, int Number, u8 Length);
void OLED_IIC_ShowHexNum(u8 Line, u8 Column, u32 Number, u8 Length);
void OLED_IIC_ShowBinNum(u8 Line, u8 Column, u32 Number, u8 Length);
void OLED_IIC_ShowFix1(u8 Line, u8 Column, int val_x10, u8 Width);

#endif
