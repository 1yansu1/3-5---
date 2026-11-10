/**
  ******************************************************************************
  * @file    stepper_encoder.h
  * @brief   MS42CG 编码器（A/B 正交 + Z 索引 + PWM 绝对角度）读取
  ******************************************************************************
  * 三种信号分别干什么用（新手必读）：
  *
  * 1. A/B 正交信号 —— 相对位置，最常用
  *    电机每转一圈输出 1000 组波形，A、B 相差 90 度。
  *    本工程用【软件外部中断解码】：
  *      - A、B 各接一条外部中断线，每来一个边沿进一次中断，
  *        把新的 A/B 电平拿去查表，正转 +1、反转 -1；
  *      - 本工程按 4 倍频计数，所以每圈 = 1000 x 4 = 4000 个计数（0.09 度）；
  *      - 只记"从上电到现在转了多少"，上电时并不知道转子在哪。
  *    轴1 = PB10(A)/PB11(B)，轴2 = PD12(A)/PD13(B)。
  *
  *    【为什么不用定时器的硬件编码器接口模式】见 stepper_config.h 第 3 节：
  *    硬件解码要求 A/B 必须接同一个定时器的 CH1+CH2，而这几个定时器
  *    全被车和板上外设占了。软件解码效果完全一样（4 倍频、方向一致），
  *    代价是转速高时 CPU 占用升高，实测 1000 转/分以内很轻松。
  *
  * 2. Z 信号 —— 每圈一个脉冲，用来数圈、对准机械零点
  *    转子每转一圈经过某个固定机械位置时，Z 输出一个脉冲。
  *    本工程接外部中断：每来一次就根据 A/B 的方向判断是正转越过还是反转
  *    越过，据此把"圈数"加一或减一。
  *    用途：长时间连续旋转时，靠 A/B 只能知道转了多少，圈数要靠 Z 累计；
  *    同时可用它校验"相邻两次 Z 之间 A/B 应该正好差 4000 个计数"，
  *    差了就说明有干扰或丢步。
  *    轴1 = PD5，轴2 = PD6。
  *
  * 3. PWM 信号 —— 绝对角度，上电就知道转子在哪
  *    MT6816 额外输出一路约 1kHz 的 PWM，占空比直接对应转子（磁轴）的
  *    绝对角度：角度 = 高电平时间 / 周期 * 360 度。
  *    A/B 只能告诉你"转了多少"，PWM 能直接告诉你"现在朝哪"，不用找零点。
  *    轴1 = PB8，用 TIM10。轴2 的 PWM（PB9）当前读不了：
  *    TIM10/TIM11 都是单通道定时器，装不下"一个定时器两个通道"的测法，
  *    要用轴2 得先改代码结构。只跑轴1 的话没影响。
  *
  * 引脚和定时器都在 stepper_config.h 里配置。
  ******************************************************************************
  */
#ifndef __STEPPER_ENCODER_H
#define __STEPPER_ENCODER_H

#include "sys.h"
#include "stepper.h"

/*========================= 初始化 =========================*/
/* 编码器 A/B + Z 中断的初始化（已被 Stepper_Init 调用，一般不用自己调） */
void Encoder_Init(void);

/* PWM 绝对角度模块的初始化（已被 Stepper_Init 调用，一般不用自己调） */
void EncoderPwm_Init(void);

/*========================= 1. A/B 相对位置 =========================*/
/**
  * 读相对位置（带符号的编码器计数），上电时为 0。
  * 每圈 4000 个计数，正转增加、反转减少（方向反了改 STEPPER_ENCODER_SIGN_LIST）。
  */
s32 Encoder_GetCount(StepperAxis_t axis);

/* 读相对角度（度）。4000 个计数 = 360 度 */
float Encoder_GetAngle(StepperAxis_t axis);

/* 把当前位置当作零点（角度、圈数、Z 记录同时清零） */
void Encoder_SetZero(StepperAxis_t axis);
void Encoder_SetZeroAll(void);

/**
  * 读转速（度/秒）。
  * 内部用"本次计数 - 上次计数"除以时间差，所以要周期性调用，
  * period_ms 填两次调用之间隔了多少毫秒。
  */
float Encoder_GetSpeedDps(StepperAxis_t axis, u32 period_ms);

/*========================= 2. Z 索引信号 =========================*/
/* 读圈数（带符号，正转越过 Z 加一，反转越过 Z 减一） */
s32 Encoder_GetZCount(StepperAxis_t axis);

/* 读最近一次 Z 信号时刻的编码器计数（可用来做零点校准） */
s32 Encoder_GetCountAtLastZ(StepperAxis_t axis);

/*========================= 3. PWM 绝对角度 =========================*/
/**
  * 读绝对角度（0 ~ 360 度）。
  * 返回值：1 = 读到了新数据，0 = 没有新数据（信号没接、断线或没上电）。
  * 建议调用周期 >= 10ms（PWM 周期约 1ms），太密会读不到新值。
  */
u8 EncoderPwm_GetAngle(StepperAxis_t axis, float *angle_deg);

/*========================= 中断入口（给 stm32f4xx_it.c 用） =========================*/
#if ENCODER_AB_SOFTWARE
/**
  * 由 EXTI15_10_IRQHandler 调用（A/B 软件解码）。
  * 和 stepper_config.h 里的 ENCODER_AB_SOFTWARE 开关联动：
  * 关掉软件解码（改回硬件解码）时这个函数就不存在了，
  * stm32f4xx_it.c 里对应的中断入口也要一起用同样的宏包起来。
  */
void Encoder_AB_IRQHandler(void);
#endif

/* 由 EXTI9_5_IRQHandler 调用 */
void Encoder_Z_IRQHandler(void);

/* 由 TIM1_UP_TIM10_IRQHandler 调用（TIM10 的中断和 TIM1_UP 共用一个向量） */
void EncoderPwm_IRQHandler(void);

#endif /* __STEPPER_ENCODER_H */
