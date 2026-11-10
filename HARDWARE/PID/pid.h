#ifndef __PID_H
#define __PID_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// 通用 PID 控制器（位置式，带积分限幅和抗饱和）
//
// 这个文件只做数学，不碰电机、不碰编码器。谁要用就自己定义一个 PID_t，
// 上电 PID_Init() 一次，之后周期性地 PID_Update()。
//
// 【为什么用"测量值微分"而不是"误差微分"】
//   设定值突然变化时，误差微分会产生一个很大的尖峰（derivative kick），
//   电机和舵机都会被这一下顶得抖一下。这里默认对测量值求微分：
//       d(error)/dt = -d(measure)/dt   （设定值不变时）
//   设定值恒定的场合（比如航向保持、定速）两者完全一样，但设定值跳变的
//   时候要平滑得多。
//
// 【积分抗饱和】
//   输出已经顶到 out_max / out_min 时，如果误差还在往同一个方向推，
//   就停止积分。否则车被墙顶住两秒钟，积分能攒到天上去，一松开车就窜。
//   i_limit 限制的是"积分项本身贡献的输出"，单位跟输出一样，调起来直观。
//
// 【单位】
//   结构体里没有单位。setpoint 和 measure 用同一个单位，输出就是
//   kp/ki/kd 对应的单位。比如：
//       速度环：setpoint/measure = mm/s，输出 = PWM
//       角度环：setpoint/measure = 度，   输出 = mm/s（差速）
//   只要调用前后自己保持一致就行。
//////////////////////////////////////////////////////////////////////////////////

typedef struct
{
    float kp;           /* 比例系数 */
    float ki;           /* 积分系数 */
    float kd;           /* 微分系数 */
    float out_min;      /* 输出下限 */
    float out_max;      /* 输出上限 */
    float i_limit;      /* 积分项输出的绝对值上限（抗饱和） */
    float deadband;     /* 误差死区：|误差| 小于它时按 0 处理 */
    float integral;     /* 积分累加值 */
    float prev_meas;    /* 上一次的测量值，用来算微分 */
    u8    first;        /* 1 = 还没算过，第一次微分强制为 0 */
} PID_t;

/**
  * 初始化一个 PID。上电调一次。
  * out_min / out_max 是输出限幅；积分项上限默认取两者绝对值里大的那个，
  * 想要更小的积分力度就再调 PID_SetIntegralLimit()。
  */
void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max);

/* 运行中改三个系数（比如串口在线调参） */
void PID_SetGains(PID_t *pid, float kp, float ki, float kd);

/* 运行中改输出限幅 */
void PID_SetOutputLimit(PID_t *pid, float out_min, float out_max);

/* 运行中改积分项上限。limit 是"积分项最多能贡献多少输出"，必须 >= 0 */
void PID_SetIntegralLimit(PID_t *pid, float i_limit);

/* 运行中改误差死区（默认 0） */
void PID_SetDeadband(PID_t *pid, float deadband);

/**
  * 清空积分和微分历史。
  * 每个动作开始前调一次，免得上一个动作攒下来的积分带进新动作。
  */
void PID_Reset(PID_t *pid);

/**
  * 算一次 PID。
  * setpoint  目标值
  * measure   当前测量值
  * dt        距离上次调用过了多少秒（必须 > 0）
  * 返回      已经限幅过的输出
  * dt <= 0 时直接返回 0，不更新任何状态。
  */
float PID_Update(PID_t *pid, float setpoint, float measure, float dt);

#endif
