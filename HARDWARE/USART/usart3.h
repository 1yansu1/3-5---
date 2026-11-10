#ifndef __USART3_H
#define __USART3_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 工程 串口3(USART3)接收驱动 —— 中断收字节，主循环随便取
//
//【这个模块干什么】
//   把 USART3 收到的字节在中断里丢进一个 256 字节的环形缓冲区，
//   主循环什么时候想取就什么时候取：不丢字节（缓冲区没满的话）、不阻塞、不等。
//   收是主角（就是本文件）；发只有几个最简单的发送函数，回显 / 回个 OK 够用。
//
//【怎么用】
//     USART3_Init(115200);                       // 上电初始化一次（GPIO + 串口 + 中断）
//
//     // 用法一：有多少取多少 —— 回显、透传、自己解析协议，用这个
//     u8  buf[32];
//     u16 n = USART3_Read(buf, 32);              // 0 = 这会儿没数据，不是出错
//
//     // 用法二：一字节一字节地取
//     s16 b = USART3_ReadByte();                 // -1 = 没数据
//
//     // 用法三：按行取 —— 串口助手一行一行发的时候配这个最省事
//     char line[64];
//     int  len = USART3_GetLine(line, 64);       // -1 = 还没凑齐一行（什么都没动）
//                                                // >=0 = 这一行几个字符，空行是 0
//                                                //       结尾的 \r\n 自动去掉，末尾自动补 '\0'
//
//     // 发数据
//     USART3_SendString("OK\r\n");
//     USART3_SendBuf(buf, n);
//
//【引脚】
//     USART3_TX -> PD8        USART3_RX -> PD9      （两个都是 AF7 复用）
//
//   为什么是这两个脚：引脚分配表里"预留 串口3 PD8 / PD9（USART3_TX / RX，自由分配）"
//   这一行就是留给现在用的。PD8 / PD9 目前哪个模块都没占（PD5 / PD6 是步进电机的
//   Z 信号，PD12~PD14 是舵机），所以这一路是干净的，加进来不会和任何东西打架。
//
//   接线，USB-TTL 和单片机【交叉】接：
//       USB-TTL 的 TX  -> PD9(USART3_RX)
//       USB-TTL 的 RX  -> PD8(USART3_TX)
//       USB-TTL 的 GND -> 单片机 GND   （必须共地，不共地一个字节都收不到）
//       USB-TTL 的 VCC 不要接（板子自己已经供电，两边都往外供会顶牛）
//   串口助手设：115200，8 位数据，无校验，1 位停止（8-N-1），没有流控。
//
//【printf 走的是另一个口，别搞混】
//   printf 在 SYSTEM/usart 里，走 USART1(PA9/PA10)，和本模块互不影响。
//   注意：要用 printf 得先在 main 里调一次 uart_init(115200)；没调就调 printf，
//   fputc 会卡在"等 TXE"的死循环里出不来，整个程序就死在那儿（这个坑很隐蔽）。
//   【2026-11-01】USART1 的 PA9/PA10 是串口屏专用
//   （HARDWARE/USART/usart1.c：PA9 发给屏、PA10 收屏的触摸/按键事件）。
//   SYSTEM/usart/usart.h 里的 EN_USART1_RX 已经改成 0（不改的话两个
//   USART1_IRQHandler 会重名，链接报重复定义）。
//   也就是说：想在 main 里加 uart_init(115200) 用 printf，先把 EN_USART1_RX
//   改回 1，同时把 usart1.c 从工程里移出去；不然 USART1 的中断归 usart1.c，
//   printf 发得出去、但收不了。
//
//【中断怎么进来的】
//   中断入口在 USER/stm32f4xx_it.c 里的 USART3_IRQHandler，里面就一行，
//   转发调用本模块的 USART3_RxIRQHandler() —— 和 tick / 编码器是同一个套路。
//
//【收不到数据先看这几条】
//   1) TX / RX 接反了（最常见）。单片机收字节的那个脚是 PD9，要接 USB-TTL 的 TX。
//   2) 没共地。
//   3) 波特率和串口助手对不上，或者串口助手那边串口没打开 / 被别的软件占着。
//   4) 看 USART3_OverflowCount() 涨不涨：涨 = 收到了但主循环没及时取走，缓冲区满了。
//      主循环刷 OLED 那一百来毫秒里是不取数据的（见 main.c 里的说明），
//      那段时间 PC 连发一千多字节就会溢出，这是正常的，不是坏了。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 想改就改这几个 =========================*/
/* 环形缓冲区大小：必须是 2 的幂（内部回绕靠 & 掩码，比 % 快，也不用判断）
   嫌不够大就 512 / 1024 往上翻，翻倍改就行 */
#define USART3_RX_BUF_SIZE  256U

/* 引脚：对应引脚分配表里的"预留 串口3 PD8 / PD9" */
#define USART3_TX_PIN_SRC   GPIO_PinSource8         /* PD8 = USART3_TX */
#define USART3_RX_PIN_SRC   GPIO_PinSource9         /* PD9 = USART3_RX */
#define USART3_TX_RX_PINS   (GPIO_Pin_8 | GPIO_Pin_9)

/* 中断优先级 3 / 2，库里最低的一档，谁都能压它：
   步进脉冲(1)、编码器捕获(2)、编码器 EXTI(3/0)、tick(3/3) 都比它高或平级。
   串口不着急：115200 下两个字节之间隔着 87us，就算被压着，
   等人家处理完（都是几微秒的活）再进来取，一个字节也丢不了。
   平级的 tick(3/3) 和它谁先谁后都无所谓，两个都很快。 */
#define USART3_IRQ_PREEMPT  3U
#define USART3_IRQ_SUB      2U

/*========================= 对外函数 =========================*/
/* 初始化：GPIO + USART3 + 接收中断 + NVIC。上电调一次就行，重复调也没事。

   bound：波特率，比如 115200，串口助手那边要设成一样的。
   USART3 挂在 APB1（42MHz）上，标准库的 USART_Init 自己会算分频，
   115200 的实际误差在 0.2% 左右，远小于能容忍的 2%，放心用。 */
void USART3_Init(u32 bound);

/* 缓冲区里现在攒了多少字节没取（随时可调；中断在不停地改，这里给的是那一瞬间的值） */
u16 USART3_Available(void);

/* 取一个字节。返回 -1 = 现在没数据（注意返回的是 s16，不是 u8，别拿 u8 接） */
s16 USART3_ReadByte(void);

/* 一次最多取 len 个字节，返回实际取到几个（0 = 没数据）。
   主循环里最常用的就是它：一趟搬一批走，不用一字节一字节地转圈 */
u16 USART3_Read(u8 *buf, u16 len);

/* 按行取：找 '\n' 结尾的一整行。缓冲区里还没有 '\n' 就返回 -1，什么都不动，
   下次进来再找；凑齐了就把这一行搬进 line（'\r' 自动丢掉，末尾自动补 '\0'，
   可以当字符串直接发出去），返回这一行几个字符，空行返回 0。

   行长超过 max_len-1 的话，整行照样从缓冲区拿走，只是内容截断到 max_len-1 个
   字符 —— 免得一行太长，把后面的数据全堵死在缓冲区里 */
int USART3_GetLine(char *line, int max_len);

/* 把缓冲区里还没取的数据全丢掉（收到一半想重新开始的时候用） */
void USART3_Reset(void);

/* 上电到现在一共丢了多少字节（自己缓冲区满 + 硬件溢出）。
   一直在收数据但这里在涨，说明主循环取慢了：把 USART3_RX_BUF_SIZE 调大点 */
u16 USART3_OverflowCount(void);

/* 发一个字节 / 一批 / 一个字符串。都是等发完才返回（115200 下一个字节最多 87us） */
void USART3_SendByte(u8 b);
void USART3_SendBuf(const u8 *buf, u16 len);
void USART3_SendString(const char *str);

/* 接收中断真正干活的函数。不是给 main 调的，
   是给 USER/stm32f4xx_it.c 里的 USART3_IRQHandler 转发用的 */
void USART3_RxIRQHandler(void);

#endif
