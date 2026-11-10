#ifndef __UART5_H
#define __UART5_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 工程 UART5 接收驱动 —— 二维码扫描模块（QL3301L）
//
// 2026-11-01 引脚调整：
//   · 视觉模块继续占 USART3 PD8/PD9，不动；
//   · 串口屏独占 USART1 PA9/PA10；
//   · 扫码模块改到 UART5：PC12 = TX，PD2 = RX。
//
//【引脚】
//     PC12 = UART5_TX  -> QL3301L 的 PIN4 UART_RXD
//     PD2  = UART5_RX  <- QL3301L 的 PIN5 UART_TXD
//     两个脚都是 AF8 复用，5V 容忍（FT）。
//
//   为什么是这两个脚：它们就是板上 MiniSD 卡座的 SDIO_CK / SDIO_CMD。
//   本工程 PC10/PC11 早就改给 UART4（X42S 轴2 反馈）了，SD 卡本来就不能用，
//   所以 PC12/PD2 也一起让出来。接好线后不要插 SD 卡，卡座空着即可。
//
//【QL3301L 的参数】
//     VCC = 3.3V（绝不能接 5V），TTL-UART，默认 9600 8N1，无流控。
//     模块 PIN4 是它的 RXD（接单片机 TX），PIN5 是它的 TXD（接单片机 RX），交叉接。
//     峰值电流约 174mA，VCC 就近加 100uF + 0.1uF。
//     PIN12 TRIG 默认是手动触发：不接的话要么用配置码改成连续/命令触发模式，
//     要么用一个空闲 IO（比如 PE7）每次给一个低脉冲。
//
//【怎么用】
//     UART5_Init(9600);                  // 上电初始化一次
//
//     char line[64];
//     int len = UART5_GetLine(line, 64); // -1 = 还没凑齐一行；>=0 = 这一行长度
//     if (len > 0)
//     {
//         // line 里就是扫到的码
//     }
//
//     UART5_SendString("...");           // 给模块发命令 / 触发
//
//   收是环形缓冲区，主循环什么时候取都行；发是阻塞的，发几个字节很快。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 想改就改这几个 =========================*/
/* 环形缓冲区大小：必须是 2 的幂（内部回绕靠 & 掩码）。256 够装几条扫码结果 */
#define UART5_RX_BUF_SIZE   256U

/* 扫码数据没有结束符时（0x0060 bit0=0 或结束符类型=11），
   连续 QR_LINE_IDLE_MS 毫秒没有新字节就认为这一行结束。 */
#define QR_LINE_IDLE_MS     30U

/* 引脚：PC12 = UART5_TX，PD2 = UART5_RX，复用功能 AF8 */
#define UART5_TX_PIN_SRC    GPIO_PinSource12
#define UART5_RX_PIN_SRC    GPIO_PinSource2
#define UART5_TX_PIN        GPIO_Pin_12
#define UART5_RX_PIN        GPIO_Pin_2

/* 中断优先级 3 / 2，和 USART1/USART3 一路：步进、编码器、tick 都能压它。
   9600 下两个字节之间隔 1ms 多，被压一会儿也丢不了字节。 */
#define UART5_IRQ_PREEMPT   3U
#define UART5_IRQ_SUB       2U

/*========================= 对外函数 =========================*/
/* 初始化：GPIO + UART5 + 接收中断 + NVIC。上电调一次就行，重复调也没事。
   bound：波特率，QL3301L 出厂默认 9600。 */
void UART5_Init(u32 bound);

/* 缓冲区里现在攒了多少字节没取 */
u16 UART5_Available(void);

/* 取一个字节。返回 -1 = 现在没数据（返回 s16，别拿 u8 接） */
s16 UART5_ReadByte(void);

/* 一次最多取 len 个字节，返回实际取到几个（0 = 没数据） */
u16 UART5_Read(u8 *buf, u16 len);

/* 按行取：找 '\r' 或 '\n' 结尾的一整行。
   缓冲区里还没有结束符就返回 -1，什么都不动；凑齐了就把这一行搬进 line
   （结束符自动去掉，末尾补 '\0'），返回这一行几个字符，空行返回 0。
   行太长时照样把整行吃掉，只截断到 max_len-1 个字符，免得堵住后面的数据。 */
int UART5_GetLine(char *line, int max_len);

/* 二维码专用的按行读取：
   模块对“写标志位/触发”命令会回 7 字节二进制应答（02 00 00 01 ...），
   本函数会先把这种应答丢掉，只返回扫到的 ASCII 行（如 341+231+451+123）。
   返回值和 UART5_GetLine() 一样：-1 = 还没凑齐一行，>=0 = 这一行长度。 */
int QR_GetLine(char *line, int max_len);

/* 把缓冲区里还没取的数据全丢掉 */
void UART5_Reset(void);

/* 上电到现在丢了多少字节（缓冲区满 + 硬件溢出） */
u16 UART5_OverflowCount(void);

/* 发一个字节 / 一批 / 一个字符串。阻塞发送，发完才返回 */
void UART5_SendByte(u8 b);
void UART5_SendBuf(const u8 *buf, u16 len);
void UART5_SendString(const char *str);

/* 接收中断真正干活的函数，给 USER/stm32f4xx_it.c 的 UART5_IRQHandler 转发用 */
void UART5_RxIRQHandler(void);

/*========================= QL3301L 模式控制 =========================*/
/* 识读模式在标志位 0x0000 的低 2 位：
       00 = 手动模式（靠 PIN12 TRIG 触发）
       01 = 命令触发模式（串口发触发命令，按键用这个最方便）
       10 = 连续模式（自动连续扫描）
       11 = 感应模式

   QR_SetMode() 写的是 0x0000 整个字节，高 6 位默认用 QR_MODE_BASE。
   QR_InitAuto() 上电会读一次模块的 0x0000，并把高 6 位记下来，
   所以你在模块里改过的 LED/静音/定位灯/补光灯设置不会被切模式改掉。
   只有自动识别失败时，才退回 QR_MODE_BASE（出厂默认 0x94）。 */
#define QR_MODE_BASE        0x94U

typedef enum
{
    QR_MODE_MANUAL  = 0,    /* 手动：靠 PIN12 TRIG 引脚 */
    QR_MODE_COMMAND = 1,    /* 命令触发：靠 QR_TriggerOnce() */
    QR_MODE_AUTO    = 2,    /* 连续：自动连续扫描 */
    QR_MODE_INDUCT  = 3     /* 感应 */
} QR_Mode_t;

/* 上电自动识别二维码模块的波特率（9600/115200/57600/38400/19200），
   并读回 0x0000 的高 6 位作为 QR_SetMode() 的基准。
   返回识别到的波特率；0 = 没识别到（保持 9600，按默认基准）。 */
u32 QR_InitAuto(void);

/* 切换识读模式。只写 RAM，立即生效；要掉电保存再调 QR_SaveConfig() */
void QR_SetMode(QR_Mode_t mode);

/* 命令触发模式下触发一次识读 */
void QR_TriggerOnce(void);

/* 把当前标志位保存到模块内部 Flash（掉电保持） */
void QR_SaveConfig(void);

#endif
