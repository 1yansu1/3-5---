#ifndef __OLED_H
#define __OLED_H
#include "sys.h"
#include "stdlib.h"
//////////////////////////////////////////////////////////////////////////////////

//STM32F407开发板
//OLED 驱动代码（SSD1306，4 线软件模拟 SPI）
//【引脚已经从原来的 PB12/PB13/PB14/PB15/PC5 改到 PE2~PE6，接线前先看下面】

//////////////////////////////////////////////////////////////////////////////////
/**
  ******************************************************************************
  * @file    oled.h
  * @brief   0.96 寸 OLED（SSD1306，128x64，7 针）驱动，4 线软件模拟 SPI
  ******************************************************************************
  * 【改引脚要动两个地方：本文件下面的 PEout 宏 + OLED_GPIO_* 宏，必须一起改】
  *
  * 一、接线（模块 7 针）
  *   +---------------+-----------+---------------------------------+
  *   | OLED 模块丝印 | STM32     | 说明                            |
  *   +---------------+-----------+---------------------------------+
  *   | GND           | GND       | 必须和开发板共地                |
  *   | VCC           | 3.3V      | 模块 3.3~5V 都认，接 3.3V       |
  *   | D0 / SCL      | PE5       | OLED_SCLK   时钟               |
  *   | D1 / SDA      | PE6       | OLED_SDIN   数据               |
  *   | RES           | PE3       | OLED_RST    低电平复位          |
  *   | DC            | PE4       | OLED_RS     0=命令 1=数据       |
  *   | CS            | PE2       | OLED_CS     低电平片选          |
  *   +---------------+-----------+---------------------------------+
  *   模块丝印各家不一样：有的写 SCL/SDA，有的写 D0/D1、SCK/MOSI、CLK/DIN。
  *   对上时序就行——D0/SCL 这一根是时钟，D1/SDA 这一根是数据。
  *
  * 二、为什么是 PE2~PE6（换引脚前必读；完整表见工程根目录《引脚分配表.txt》）
  *   原来这份代码用的是 PB12/PB13/PB14/PB15/PC5 —— 那是板上 8 脚屏接口的
  *   位置（原理图上的 TFT 排针 P2），但：
  *     PB12/PB13  撞车（车那套的 BIN1/BIN2）        -> 必须换
  *     PC5 / PB1  也在车上 / 在板载屏接口上          -> 不用
  *     PB14/PB15  板载屏接口专用                     -> 不用
  *   所以整套换成 PE2~PE6，挑它们的理由：
  *     ① 不在桌面《电机引脚定义表》里。表里被禁掉的是
  *        PA0 PA1 PA2 PA3 | PC13 PC1 PC2 PC3 | PB12 PB13 PB0 PB1
  *        PC6 PC7 | PA15 PB3 | PA6 PA7 | PB6 PB7
  *     ② 这块板 PE 口一个板载外设都没接。板载占了的是
  *        PA0/PA1(板载灯+键) | PA9/PA10(串口1) | PA13/PA14(SWD)
  *        PB12~PB15/PC5(屏接口) | PC8~PC12(SD 卡) | PA15/PB3~PB5(SPI Flash)
  *        PC14/PC15/PD0/PD1(晶振)
  *     ③ 本工程自己已经占掉的引脚里一个 PE 都没有：
  *        PA8/PC0(步进 STEP/DIR) | PB10/PB11/PD5/PB8(编码器 A/B/Z/PWM)
  *        PD12~PD14(3 路舵机)
  *        将来要加第二路步进，用到的是 PE11(STEP2) 和 PC4(DIR2)，
  *        和 PE2~PE6 不重叠。
  *     ④ PE2~PE6 全部引到板上 P3/P4 那两排 2x22 排针上，位置挨着，接线方便。
  *   【PE9 在 LQFP100 封装上不存在】，别想着用它。
  *
  * 三、不占用任何外设资源
  *   SCLK/SDIN 是用位带操作（PEout）软件模拟出来的 SPI，不用 SPI 外设。
  *   代价是 PE2/PE3/PE4 的 TRACECLK/TRACED0/TRACED1、PE5/PE6 的 TIM9_CH1/CH2
  *   这几个复用功能就不能再用了 —— 本工程本来也用不到（板子走 SWD 下载，
  *   不用 ETM 跟踪；TIM9 在这块板上凑不出可用引脚）。
  *   结论：OLED 不抢定时器、不抢 SPI，和步进、舵机完全不打架。
  *
  * 四、【画完必须刷新】——这份代码最容易踩的坑
  *   OLED_ShowChar / OLED_ShowString / OLED_ShowNum / OLED_ShowInt /
  *   OLED_ShowFix1 / OLED_DrawPoint / OLED_Fill 这些函数只改内存里的显存，
  *   屏幕不会立刻变。要调用 OLED_Refresh_Gram() 才真正刷到屏上
  *   （每次写约 1KB，几毫秒）。OLED_Clear() 内部自带刷新，不用再调。
  *   现象：字画了看不见或者只看见一半，十有八九就是忘了刷新。
  *
  * 五、函数列表
  *   OLED_Init()                       初始化（复位 + 清屏），上电调一次
  *   OLED_Clear()                      清屏
  *   OLED_Refresh_Gram()               把显存刷到屏上
  *   OLED_ShowChar(x,y,chr,size,mode)  一个字符，size=12/16/24，mode: 1 正常 0 反白
  *   OLED_ShowString(x,y,"str",size)   字符串（只有 ASCII 字库，没有汉字）
  *   OLED_ShowNum(x,y,num,len,size)    无符号整数，len=显示几位，前面补空格
  *   OLED_ShowInt(x,y,num,size)        有符号整数，自动带 '-' 号（新增）
  *   OLED_ShowFix1(x,y,val_x10,size)   带 1 位小数，val_x10=实际值 x10（新增）
  *   OLED_DrawPoint(x,y,t)             画点，x:0~127 y:0~63，t: 1 填充 0 清空
  *   OLED_Fill(x1,y1,x2,y2,dot)        填充矩形
  *   OLED_Display_On() / _Off()        开屏 / 关屏
  *   坐标单位是像素，整屏 128x64；16 号字一行占 16 像素，正好排 4 行，
  *   一行能放 16 个字符（128 / 8）。
  ******************************************************************************
  */

/*===================== OLED 引脚定义（改引脚改这一段）=====================*/
#define OLED_CS 	PEout(2)
#define OLED_RST 	PEout(3)
#define OLED_RS 	PEout(4)

/*使用4线串行接口时使用 */
#define OLED_SCLK 	PEout(5)
#define OLED_SDIN 	PEout(6)

/**
  * OLED_Init() 里要开的 GPIO 时钟、端口和引脚掩码。
  * 【和上面 5 个宏必须一一对应】改了宏不改正下面这三行的引脚掩码，
  * 那个脚就一直是复位后的默认状态（输入），屏幕必然点不亮。
  */
#define OLED_GPIO_CLK		RCC_AHB1Periph_GPIOE
#define OLED_GPIO_PORT		GPIOE
#define OLED_GPIO_PINS		(GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6)

#define OLED_CMD  	0		//写命令
#define OLED_DATA 	1		//写数据

/*OLED控制用函数*/
void OLED_WR_Byte(u8 dat,u8 cmd);
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Refresh_Gram(void);

void OLED_Init(void);
void OLED_Clear(void);
void OLED_DrawPoint(u8 x,u8 y,u8 t);
void OLED_Fill(u8 x1,u8 y1,u8 x2,u8 y2,u8 dot);
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size,u8 mode);
void OLED_ShowNum(u8 x,u8 y,u32 num,u8 len,u8 size);
void OLED_ShowInt(u8 x,u8 y,int num,u8 size);
void OLED_ShowFix1(u8 x,u8 y,int val_x10,u8 size);
void OLED_ShowString(u8 x,u8 y,const u8 *p,u8 size);
#endif
