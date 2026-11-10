#ifndef __X42S_H
#define __X42S_H

#include "stm32f4xx.h"

/*
 * ZDT X42S 反馈串口（只读误差/位置/状态，不参与脉冲控制）
 *
 *   电机1：USART2
 *       PD5 = USART2_TX  -> X42S M1 的 R/A/H（X42S 的 RX）
 *       PD6 = USART2_RX  <- X42S M1 的 T/B/L（X42S 的 TX）
 *
 *   电机2：UART4
 *       PC10 = UART4_TX  -> X42S M2 的 R/A/H
 *       PC11 = UART4_RX  <- X42S M2 的 T/B/L
 *
 *   视觉模块继续用 USART3 PD8/PD9，调试继续用 USART1 PA9/PA10。
 *   注意：PC10/PC11 原来是 SD 卡脚，本工程不用 SD 卡，所以拿来给 UART4。
 *         如果以后要接 SD 卡，这里需要重新分配（或改成一条 TTL 总线）。
 *
 *   X42S 菜单：
 *       P_Serial = UART_FUN
 *       UartBaud = 115200
 *       Checksum = 0x6B
 *       ID_Addr  = 1（两路独立串口，两台都可以用 1）
 */

#define X42S_MOTOR_1        0U
#define X42S_MOTOR_2        1U

#define X42S_OK             0U
#define X42S_ERROR          1U
#define X42S_TIMEOUT        2U

void X42S_Init(void);

/* 读位置误差，单位度；Emm 固件下就是屏幕上的 err */
u8 X42S_ReadError(u8 motor, float *err_deg);

/* 读实时位置，单位度（Emm 固件是单圈 0~360） */
u8 X42S_ReadPosition(u8 motor, float *pos_deg);

/* 读电机状态标志：bit1=到位 Prf_TF，bit3=堵转保护 Cgp_TF，bit0=使能 Ens_TF */
u8 X42S_ReadStatus(u8 motor, u8 *status);

/* 解除堵转/过热/过流保护：发送 [ID] 0E 52 6B */
u8 X42S_ClearStall(u8 motor);

void X42S_USART2_IRQHandler(void);
void X42S_UART4_IRQHandler(void);

#endif
