#ifndef __MAIXCAM_H
#define __MAIXCAM_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 工程 MaixCAM2 视觉模块通信驱动
//
//【这个模块干什么】
//   MaixCAM2 每识别完一帧，就从 UART4(A21/A22) 以 115200 发一行 ASCII：
//       检测到目标 ->  "320,240\n"      x,y = 检测框中心在画面里的像素坐标
//       没检测到   ->  "0,0\n"
//   本模块把这些行解析出来，主循环随时取最新的 x,y 显示到 OLED / 交给控制用。
//
//   反方向（STM32 -> 摄像头）：
//       第 3～13 步跑完 -> "001_OK\n"
//       第 14～24 步跑完 -> "002_OK\n"
//   摄像头收到后切换到下一个目标，并回一行 "T<数字>\n"（如 "T3"）确认；
//   STM32 收到 T 行后才允许下一段按坐标触发，避免拿上一件物品的旧坐标误触发。
//   发消息用 MaixCAM_SendString()。
//
//   MaixCAM2 那边配套的代码：E:\MAIXCAM2代码\2-1 Color_YOLO通信.py
//   串口在 A21 = UART4_TX / A22 = UART4_RX，115200-8-N-1。
//
//【接线】
//       MaixCAM2 A21 (UART4_TX) --> PD9 (STM32 USART3_RX)   ← 必须接（收坐标）
//       MaixCAM2 A22 (UART4_RX) <-- PD8 (STM32 USART3_TX)   ← 必须接（发 001_OK）
//       GND 必须共地，IO 是 3.3V 电平，不要直接接 5V。
//   底层用工程里现成的 USART3 驱动（HARDWARE/USART/usart3.c），
//   PD8/PD9 在引脚分配表里本来就是留给视觉模块的，不会和别的外设打架。
//
//【怎么用】
//     MaixCAM_Init(115200);             // 上电初始化一次
//     while (1) {
//         MaixCAM_Task();               // 主循环里勤调，收到一行解析一行
//         if (MaixCAM_HasTarget()) {
//             s16 x, y;
//             MaixCAM_GetCoord(&x, &y); // x,y 是画面坐标，原点左上角
//         }
//     }
//
//【三种状态，OLED 上一眼能分清是哪儿的问题】
//     MaixCAM_Online()    == 0   -> 1 秒内一行都没收到：没接线 / 波特率不对 / 摄像头没跑
//     MaixCAM_HasTarget() == 0   -> 有数据，但摄像头发来的是 "0,0"：画面里没目标
//     MaixCAM_HasTarget() != 0   -> 拿到坐标
//   出问题时看 MaixCAM_FrameCount()（收全几行）和 MaixCAM_BadCount()
//   （格式不对的行数）涨不涨，思路和 usart1.h 里写的一样。
//
//【注意】
//   1) USART3 中断入口在 USER/stm32f4xx_it.c 里，已经接好，不用动；
//   2) 不要再单独调 USART3_Init()，MaixCAM_Init() 里已经调了；
//   3) MaixCAM_Task() 不阻塞：一次把缓冲区里所有完整的行取完就返回；
//   4) 超时判断依赖 SYSTEM/tick，必须在 Tick_Init() 之后调 MaixCAM_Init()
//      （main() 里 Motion_Init() 会调 Tick_Init，本模块的初始化排在它后面）。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 想改就改这几个 =========================*/
/* 超过这么久没收到完整的一行，就认为摄像头掉线（Online = 0）。
   MaixCAM2 正常跑 YOLO 一秒几十行，1 秒已经非常宽松；
   如果摄像头端加了发送间隔（SEND_INTERVAL_MS），这里别比它小太多。 */
#define MAIXCAM_TIMEOUT_MS   1000U

/* 一行的最大长度。协议只有 "x,y"，最多十来个字符，32 很富余 */
#define MAIXCAM_LINE_MAX     32U

/*========================= 对外函数 =========================*/
/* 初始化：打开 USART3(PD8/PD9) + 清空解析状态。
   bound 必须和 MaixCAM2 那边的 UART_BAUD 一致（默认 115200）。 */
void MaixCAM_Init(u32 bound);

/* 主循环里勤调：把 USART3 缓冲区里已经收完整的行全取出来解析。
   不阻塞、不等数据；没有新行就立刻返回。 */
void MaixCAM_Task(void);

/* 1 = 最近 MAIXCAM_TIMEOUT_MS 内收到过有效行（摄像头在线）
   0 = 掉线 / 上电还没收到过 */
u8 MaixCAM_Online(void);

/* 1 = 最新一行是目标坐标（不是 "0,0"）
   0 = 没目标 / 还没收到过有效行 */
u8 MaixCAM_HasTarget(void);

/* 取最新坐标（像素，原点在画面左上角）。
   指针可以传 0（不想取的那个）；还没收到过有效行时保持上一次的值不变 */
void MaixCAM_GetCoord(s16 *x, s16 *y);

/* 向 MaixCAM2 发一段文本，一般以 '\n' 结尾。阻塞发送（115200 下 1 字节约 87us），
   只用来发短消息；main.c 用它发 "001_OK\n" / "002_OK\n"。 */
void MaixCAM_SendString(const char *str);

/* 摄像头最近一次确认的目标数字（"T<数字>" 里的数字）。0 = 还没收到过 */
u8 MaixCAM_TargetClass(void);

/* 1 = 收到过 T<数字> 确认行。main.c 在发 001_OK / 002_OK 前用
   MaixCAM_ClearTargetSwitched() 清掉，然后等它重新变 1，
   确认摄像头已经切到下一个目标，再开始判新目标的坐标 */
u8 MaixCAM_TargetSwitched(void);
void MaixCAM_ClearTargetSwitched(void);

/* 上电到现在解析成功的行数（摄像头每帧发一行） */
/* 三个带数字的圆（粗加工区放置对位）：左=1，中=2，右=3。
   摄像头每帧发一行 "Cx1,y1,x2,y2,x3,y3"，没看到的圆用 0,0 代替。 */
u8  MaixCAM_HasCircles(void);      /* 1 = 三个圆都看到了 */
void MaixCAM_GetCircles(s16 *xs, s16 *ys);
u32 MaixCAM_CircleFrames(void);    /* 圆坐标行计数，判断是否新数据 */
void MaixCAM_ClearCircles(void);

/* 粗加工区放置对位：同心框拟合出的竖直切线
   摄像头每帧发一行 "Vtx1,ty1,tx2,ty2,rx,ry"：
     (tx1,ty1)-(tx2,ty2) = 切线， (rx,ry) = 圆环中心；没找到发全 0。 */
u8  MaixCAM_HasVLine(void);
void MaixCAM_GetVLine(s16 *v);
u32 MaixCAM_VFrames(void);

u32 MaixCAM_FrameCount(void);

/* 上电到现在格式不对、被丢掉的行数（波特率不对 / 接线干扰时会涨） */
u32 MaixCAM_BadCount(void);

#endif
