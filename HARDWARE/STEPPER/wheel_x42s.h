#ifndef __WHEEL_X42S_H
#define __WHEEL_X42S_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
//车底盘四个 ZDT X42S 闭环步进电机，共用一条 TTL 串口
//
//   USART6：PC6 = TX -> 四个电机的 R/A/H（电机收）
//           PC7 = RX <- 四个电机的 T/B/L（电机发）
//           四个电机和 STM32 必须共地。
//
//   PC6/PC7 原来给左上轮的编码器（TIM8），换步进以后空出来，正好给 USART6。
//
//   电机 ID（和 pwm.h 的 MotorId_t 顺序一致）：
//       左上 = 1   左下 = 2   右下 = 3   右上 = 4
//
//   每个电机的菜单/上位机都要设成：
//       P_Serial = UART_FUN       （串口控制，不是脉冲控制）
//       UartBaud = 115200
//       Checksum = 0x6B
//       ID_Addr  = 1/2/3/4（按上面的位置）
//       En       = Hold           （上电常使能，零速时闭环锁住）
//
//   协议按说明书 X 固件实现（X42S/Y42 的 X 固件）：
//       使能：      [ID] F3 AB 01 00 6B
//       速度模式：  [ID] F6 方向 加速(2字节,RPM/s) 速度(2字节,0.1RPM) 00 6B
//       读位置：    [ID] 36 6B
//       状态：      [ID] 3A 6B -> [ID] 3A 状态 6B，bit2/bit3 = 堵转，驱动自动发 0E 52 6B 清
//       返回位置：  [ID] 36 符号 位置(4字节,大端) 6B，X 固件位置/10 = 度
//
//   如果实物是 Emm 固件，把 wheel_x42s.c 里的 WHEEL_X_FIRMWARE 改成 0，
//   速度帧和位置换算会跟着换（Emm 速度单位 1RPM、位置 65536/圈）。
//
//   方向/位置符号：电机装在左/右两侧，正转对应的物理方向不一定一样。
//   wheel_x42s.c 顶部有两张表：
//       s_dir_fwd[i]  正速度（车往前）时给电机的方向位，0=CW，1=CCW
//       s_pos_sign[i] 电机位置读数 -> “车往前为正”的符号，+1 或 -1
//   装好后先架空让四个轮子“往前”转：
//   哪个轮子反转，就把它的 s_dir_fwd 翻一下，同时 s_pos_sign 也翻一下。
//////////////////////////////////////////////////////////////////////////////////

#define WHEEL_X_UART_BAUD       115200U

/* X 固件：位置单位 0.1°，一圈 3600；Emm 固件在 .c 里换算成同一口径 */
#define WHEEL_X_UNITS_PER_REV   3600.0f

/* 轮子直径 80mm -> 周长 251.327mm，和原来编码器口径一致 */
#define WHEEL_X_CIRCUM_MM       251.327f

/* 位置轮询周期：四个轮子轮流问，每个轮子大概 4 倍这个时间更新一次 */
#define WHEEL_X_POLL_MS         5U

/* 速度命令的加速度，单位 RPM/s。
   STM32 那边还有 1800mm/s^2 的软启动斜坡，这里给大一点让电机跟得上，
   又不至于一给指令就冲。1800mm/s^2 约等于 430RPM/s。 */
#define WHEEL_X_ACC_RPM_S       5000U

void  WheelX_Init(void);                 /* 上电初始化一次：GPIO/USART/NVIC + 四个电机使能 */
void  WheelX_Task(void);                 /* 主循环里勤调：解析位置回包、轮询位置 */
void  WheelX_SetSpeedAll(const s16 *mms);/* 一次给四个轮子速度，单位 mm/s，+ = 车往前 */
void  WheelX_SetFastUpdate(u8 fast);    /* 1 = 转弯快速模式：10ms、无轮询 */
void  WheelX_EnableAll(void);           /* 四台重新使能（台架测试用） */
void  WheelX_ClearStallAll(void);       /* 四台清一次堵转保护 */
void  WheelX_SetSpeedAllNoSync(const s16 *mms); /* 不等同步触发，立即执行 */
void  WheelX_SetSpeedOneNoSync(u8 idx, s16 mms); /* 单台立即执行 */
void  WheelX_SetSpeedAllSpaced(const s16 *mms, u8 sync); /* 四轮帧间留 2ms */
void  WheelX_SetBaud(u32 baud);          /* 运行中改波特率（台架测试） */
void  WheelX_StopAllSlow(void);          /* 停止帧之间留间隔（台架测试） */
void  WheelX_DirectionTest(void);        /* 上电四轮正转方向测试，不返回 */
void  WheelX_StopAll(void);              /* 四个轮子速度给 0（闭环锁住） */
s32   WheelX_GetCount(u8 id);            /* 位置计数，0.1°（Emm 已换算），车往前为正 */
float WheelX_GetDistanceMM(u8 id);       /* 位置换算成轮子走过的 mm */
float WheelX_GetSpeedMMS(u8 id);         /* 最近一次位置回包算出的轮速 mm/s */
u8    WheelX_IsOnline(u8 id);            /* 1 = 最近收到过该电机的位置回包 */
u8    WheelX_AnyOnline(void);            /* 1 = 四台中至少一台在回位置包（台架自检用） */
u16   WheelX_RxCount(void);              /* 上电以来收到多少字节（台架诊断） */

void  WheelX_IRQHandler(void);           /* USART6 中断，在 stm32f4xx_it.c 里转发 */


void  WheelX_BenchTest(void);           /* 台架自检：不返回；测完把 WHEEL_BENCH_TEST_ENABLE 改回 0 */
void  WheelX_LoopTest(void);            /* 串口回环：PC6-PC7 短接，D2 常亮=通过 */

/* 位置模式相对移动：四个轮子各走 mm（+ = 向前），速度 mm/s，acc 0~255。
   内部按 3200 脉冲/圈换算，四帧间隔 3ms，最后广播同步触发。 */
void  WheelX_MoveRelativeMM(const float mm[4], float speed_mms, u8 acc);
u8    WheelX_PosMoveBusy(void);          /* 1 = 位置模式还没走到位；0 = 到位/空闲 */
u8    WheelX_PosMoveTimedOut(void);      /* 1 = 上一次位置移动超时，没正常到位 */
void  WheelX_SyncPositions(void);         /* 停车时同步刷新四台位置，取基准前调用 */
#endif
