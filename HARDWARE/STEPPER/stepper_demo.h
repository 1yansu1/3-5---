#ifndef __STEPPER_DEMO_H
#define __STEPPER_DEMO_H

#include "stm32f4xx.h"

/* 这三个量在 main.c 顶部定义，改参数去 main.c 改 STEPPER_DEMO_xxx 宏 */
extern const u8    g_stepper_demo_enable;
extern const u32   g_stepper_demo_freq_hz;
extern const float g_stepper_demo_revs[2];
extern const u8    g_stepper_auto_correct;

/*
 * X42S 步进演示 / 误差反馈 / 堵转恢复
 * 函数都在这里，可调参数放在 main.c 顶部（下面用 extern 声明）。
 * main.c 只调用 Stepper_DemoInit()、Stepper_DemoShowBoot()、Stepper_DemoTask()。
 *
 * 两台电机：
 *   轴1 STEP=PA8(TIM1_CH1) / DIR=PC0 / 反馈 USART2 PD5/PD6
 *   轴2 STEP=PE11(TIM1_CH2)/ DIR=PC4 / 反馈 UART4 PC10/PC11
 */


/* 返回 1 = 步进演示开启；0 = 关闭（走小车原来的 K1 流程） */
u8 Stepper_DemoEnabled(void);

/* 初始化 TIM1 脉冲、DIR、X42S 反馈串口；演示关闭时什么都不做 */
void Stepper_DemoInit(void);

/* 画步进开机界面；返回 1 = 已画，0 = 演示关闭，main 自己去画小车界面 */
u8 Stepper_DemoShowBoot(void);

/* K1 任务：返回 1 = 这次按键被步进演示消费，主循环不要再走小车 K1 */
u8 Stepper_DemoTask(void);

#endif
