/**
  ******************************************************************************
  * @file    stepper.h
  * @brief   42 步进电机 STEP/DIR 脉冲输出（TIM1 双通道，发够步数自动停）
  ******************************************************************************
  * 工作原理（新手必读）：
  *
  * 1. D36A 是"脉冲 + 方向"型驱动器：
  *    - STEP 引脚每来一个上升沿，电机就转一个细分步；
  *    - DIR 引脚的电平决定往哪边转。
  *
  * 2. 本驱动用 TIM1 的"输出比较 - 翻转模式"产生脉冲：
  *    - TIM1 以 1MHz 计数（每 1us 加 1）；
  *    - 每当计数值追上比较寄存器 CCR 时，引脚自动翻转一次并进中断；
  *    - 中断里把 CCR 往后推一个"半周期"，如此往复就得到方波；
  *    - 翻转 2 次 = 1 个完整脉冲，所以发 N 步需要翻转 2N 次；
  *    - 翻转次数够了就关掉该通道 —— 这就实现了"发固定步数后自动停"。
  *
  * 3. 相比"PWM 模式 + 数脉冲"，这种方式的好处是两个轴可以用同一个定时器
  *    输出互不相干的频率和步数（CCR1 管轴1，CCR2 管轴2）。
  *
  * 4. 换向必须在电机停稳后进行，运行中换向会丢步，接口会返回 STEPPER_BUSY。
  *
  * 【2026-10-31】当前用 ZDT X42S 第二代闭环步进电机（两台）：脉冲/方向
  * 控制，编码器在电机内部，不接外部 A/B/Z/PWM。STEPPER_ENCODER_ENABLE=0 时
  * Stepper_MoveToAngle() 等闭环接口直接返回 STEPPER_ERROR；相对角度/圈数
  * 请用 Stepper_TurnRevs()/Stepper_TurnAngle()，电机内部自己闭环。
  ******************************************************************************
  */
#ifndef __STEPPER_H
#define __STEPPER_H

#include "sys.h"
#include "stepper_config.h"

/* 轴编号。轴2 是否可用由 stepper_config.h 的 STEPPER_AXIS_COUNT 决定 */
typedef enum
{
    STEPPER_AXIS_1 = 0,
    STEPPER_AXIS_2 = 1
} StepperAxis_t;

/* 返回值 */
#define STEPPER_OK          0   /* 成功 */
#define STEPPER_ERROR       1   /* 参数错误 */
#define STEPPER_BUSY        2   /* 该轴上一段脉冲还没发完 */

/* DIR 电平 */
#define STEPPER_DIR_POS     1   /* 正转 */
#define STEPPER_DIR_NEG     0   /* 反转 */

/**
  * 初始化（main 里调用一次）。
  * 会把 TIM1、STEP 引脚、DIR 引脚、中断全部配好，初始化后电机不会动。
  */
void Stepper_Init(void);

/**
  * 设置转向。运行中调用会返回 STEPPER_BUSY，不会生效。
  * positive 用 STEPPER_DIR_POS / STEPPER_DIR_NEG；
  * 实际电平还要经过 stepper_config.h 的 STEPPER_DIR_POSITIVE_LIST 换算，
  * 所以这里填"逻辑正转"就行，电机装反了去改配置宏，不用改代码。
  */
u8 Stepper_SetDir(StepperAxis_t axis, u8 positive);

/* 读回当前转向 */
u8 Stepper_GetDir(StepperAxis_t axis);

/**
  * 发 steps 个脉冲，频率 freq_hz（10 ~ 20000），发完自动停，立即返回不等待。
  * 该轴还没发完时再次调用会返回 STEPPER_BUSY。
  */
u8 Stepper_Move(StepperAxis_t axis, u32 steps, u32 freq_hz);

/**
  * 先设方向再发脉冲（等价于 Stepper_SetDir + Stepper_Move，省一次调用）。
  */
u8 Stepper_MoveDir(StepperAxis_t axis, u8 positive, u32 steps, u32 freq_hz);

/**
  * 给正在跑的脉冲串"续杯"：追加 steps 个脉冲并把频率改成 freq_hz，
  * 新旧脉冲无缝衔接（用来实现连续旋转）。
  * 该轴空闲时等效于 Stepper_Move()。
  * 注意：运行中不能换向，要换向请先 Stepper_Stop 再 Stepper_SetDir。
  */
u8 Stepper_Feed(StepperAxis_t axis, u32 steps, u32 freq_hz);

/**
  * 只改频率、不加脉冲 —— 给正在走的那一段换速度。
  *
  * 和 Stepper_Feed 的区别：Feed 会追加脉冲（总行程变长），
  * 这个只动速度，行程一个脉冲都不多不少。加减速就是靠它实现的，
  * 换速度时脉冲串连续不断，听不出换挡。
  *
  * 【注意】该轴空闲时调用会返回 STEPPER_ERROR（没有"正在走的那一段"），
  * 这属于正常情况，不是故障。
  */
u8 Stepper_ChangeFreq(StepperAxis_t axis, u32 freq_hz);

/**
  * 连续旋转：内部不断给自己续脉冲，转到 Stepper_Stop 为止。
  * 注意必须在电机停稳后再换向。
  */
u8 Stepper_Run(StepperAxis_t axis, u8 positive, u32 freq_hz);

/* 立即停止 */
void Stepper_Stop(StepperAxis_t axis);
void Stepper_StopAll(void);

/* 该轴是否还在发脉冲（1 = 忙） */
u8 Stepper_IsBusy(StepperAxis_t axis);

/* 查询剩余还没发完的步数 */
u32 Stepper_GetRemaining(StepperAxis_t axis);

/**
  * 查询累计发出的脉冲数（带符号，正转加、反转减）。
  * 这是"开环的位置"，只反映发了多少脉冲，不反映电机有没有丢步。
  * 想拿真实位置请用编码器（stepper_encoder.h）。
  */
s32 Stepper_GetPulseCount(StepperAxis_t axis);

/* 把累计脉冲数清零 */
void Stepper_ResetPulseCount(StepperAxis_t axis);

/*========================= 5. 闭环与自检 =========================*/
/*
 * 上面 1~4 节是"开环"：只管发脉冲，不关心电机到底转到哪了。
 * 这一节把编码器用起来，做成两个最常用的功能，main 里一行就能调用。
 *
 * 【重要】这一节的函数都是"阻塞"的：调用后会卡在函数里等电机转完才返回，
 * 期间不会响应按键、不能干别的活。适合放在初始化阶段，或"转到位再继续"的
 * 场合。如果要一边走一边响应按键，请用开环的 Stepper_Move() +
 * 主循环里查 Stepper_IsBusy()。
 */

/* 角度 <-> 编码器计数 换算。本工程每圈 4000 个计数 = 360 度 */
s32   Stepper_DegToCounts(float deg);
float Stepper_CountsToDeg(s32 counts);

/**
  * 阻塞等待该轴把当前这一段脉冲发完。
  * timeout_ms = 0 表示一直等；非 0 表示最多等这么多毫秒，超时就强制停车
  * 并返回 STEPPER_ERROR（防止电机堵转时程序永远卡死）。
  */
u8 Stepper_WaitDone(StepperAxis_t axis, u32 timeout_ms);

/**
  * 闭环移动到绝对角度（阻塞）。
  *
  * 工作方式：读编码器 -> 算出还差多少 -> 补发对应的脉冲 -> 再读一次，
  * 反复几轮直到误差进入 stepper_config.h 里的 CL_TOLERANCE_COUNTS，
  * 或者调够 CL_MAX_ROUNDS 轮仍然到不了位就放弃。
  *
  * target_deg : 目标角度（度），以"上电时电机所在的位置"为 0 度，
  *              正数正转、负数反转，可以给 720.0f 这样的大角度。
  * freq_hz    : 每轮补发脉冲时的速度（Hz，10 ~ 20000）。
  *
  * 返回 STEPPER_OK 表示已到位；返回 STEPPER_ERROR 表示参数错、卡住或超时。
  *
  * 【用之前必须先接好编码器】这个函数完全靠编码器判断"到没到位"。
  * 编码器没接、线松了或 A/B 接反时，它会一轮轮以为"还没走到"而不停补发
  * 脉冲，电机要转好久才停（函数里有"读数一轮没变就放弃"的兜底，但前几轮
  * 电机还是会白转）。只是想把电机转一个角度，请用开环的
  * Stepper_TurnAngle / Stepper_TurnRevs。
  */
u8 Stepper_MoveToAngle(StepperAxis_t axis, float target_deg, u32 freq_hz);

/**
  * 相对转动指定角度（阻塞，开环）。
  *
  * 跟 Stepper_MoveToAngle 的区别，别搞混：
  *     Stepper_MoveToAngle(a, 90.0f, f)         "转到 90 度位置"（绝对，闭环）
  *     Stepper_TurnAngle  (a, 90.0f, f, &lost)  "从当前位置再转 90 度"（相对，开环）
  * 第二次调用 Stepper_MoveToAngle(a, 90.0f, f) 电机不会动（已经在 90 度了），
  * 而 Stepper_TurnAngle 会再走 90 度。想按几次键就走几段，用这个才符合直觉。
  *
  * 【为什么是开环】开环 = 只管把该发的脉冲发完就停，全程不看编码器。
  * 这个函数原来是用闭环实现的，结果编码器一旦没接或线松了，闭环就一轮轮
  * 以为"还没走到"，不停补发脉冲，电机停不下来。转多少度是个明确的动作，
  * 不该因为一个外接编码器出问题就失控，所以改成开环。
  *
  * deg      : 要转过的角度（度）。正数正转，负数反转，0 表示原地不动直接返回。
  * freq_hz  : 转速（Hz，10 ~ 20000）。这是匀速段的频率，起步和收尾会自动加减速。
  * lost_deg : 出参，可以传 NULL。传了的话，函数转完会读一次编码器核对，
  *            把"实际角度 - 理论角度"写进去（正 = 多转了，负 = 少转了）。
  *            编码器没接时这个值会正好差一整圈数（如转 5 圈报 -1800 度）。
  *            【前提】编码器要接好、且方向配置（STEPPER_ENCODER_SIGN_LIST）正确才准。
  *
  * 【会自动加减速，不用自己管】起步用 STEPPER_START_FREQ_HZ 慢慢升到
  * freq_hz，走完再降回来（见 stepper_config.h 第 8 节）。这是必须的：
  * 步进电机静止时能直接跟上的频率只有 1~3kHz，不加速的话频率一设高，
  * 电机只会原地嗡嗡响一步都不走。想关掉就把 freq_hz 设成不高于
  * STEPPER_START_FREQ_HZ，那时斜坡自动退化成恒定频率。
  *
  * 返回 STEPPER_OK 表示脉冲发完了；STEPPER_ERROR 表示参数错，
  * 或者被超时截停（卡住、堵转）。
  *
  * 用法：
  *     float lost;
  *     Stepper_TurnAngle(STEPPER_AXIS_1,  90.0f, 2000U, &lost);  // 正转 90 度
  *     Stepper_TurnAngle(STEPPER_AXIS_1, -45.0f, 2000U, 0);      // 反转 45 度，不核对
  */
u8 Stepper_TurnAngle(StepperAxis_t axis, float deg, u32 freq_hz, float *lost_deg);

/**
  * 相对转动指定圈数（阻塞，开环）。
  *
  * revs     : 要转的圈数。正数正转，负数反转，可以带小数，例如 0.5f 是半圈。
  *            本工程每圈 3200 个脉冲，转 5 圈就是发 16000 个脉冲，
  *            速度 5000Hz 时 3.2 秒，12000Hz 时 1.3 秒，嫌慢就把频率调大。
  * freq_hz  : 转速（Hz，10 ~ 20000），匀速段速度，起步收尾自动加减速。
  * lost_deg : 出参，可以传 NULL，含义同 Stepper_TurnAngle。
  *
  * 【一次别转太多圈】编码器是 16 位定时器，核对时最多可靠读到约 ±32767 个
  * 计数（每圈 4000 计数），也就是约 ±8 圈。超过这个范围，转动本身还是准的
  * （开环嘛），但 lost_deg 会失真、不能再信。要转更多请分几次调用。
  *
  * 用法：
  *     float lost;
  *     Stepper_TurnRevs(STEPPER_AXIS_1,  5.0f, 12000U, &lost);  // 正转 5 圈
  *     Stepper_TurnRevs(STEPPER_AXIS_1, -0.5f,  2000U, 0);      // 反转半圈，不核对
  */
u8 Stepper_TurnRevs(StepperAxis_t axis, float revs, u32 freq_hz, float *lost_deg);
/* 非阻塞版：启动后立即返回，加减速在主循环 Stepper_AsyncTask() 里更新，
   两轴可同时各调一次并行运动（放置动作使用）。 */
u8 Stepper_TurnRevsAsync(StepperAxis_t axis, float revs, u32 freq_hz);
void Stepper_AsyncTask(void);


/**
  * 开环走一段，再用编码器核对真实转过的角度（阻塞），用来查丢步。
  * 参数跟 Stepper_MoveDir 一样：方向 + 脉冲数 + 频率。
  *
  * 返回 STEPPER_OK 时，*lost_deg = 实际角度 - 理论角度（度）：
  *     接近 0      -> 没丢步
  *     负得比较多  -> 少转了（丢步，通常转速太快或驱动器电流太小）
  *     正得比较多  -> 多转了（一般是指令频率被抬高了，或有机械回程差）
  * 拿绝对值跟自己的阈值比较即可，例如 |偏差| > 1.8 度就报警。
  *
  * 返回 STEPPER_ERROR 时 *lost_deg 不会被写，调用方必须判返回值！
  * 不能像以前那样只看偏差——出错(比如卡住被超时截停)和"没丢步"的偏差
  * 都是 0，只看偏差会把故障当成正常。
  *
  * 用法：
  *     float lost;
  *     if (Stepper_MoveAndCheck(AXIS, dir, 3200, 1000, &lost) != STEPPER_OK)
  *     {
  *         ... 没转成，报警 ...
  *     }
  */
u8 Stepper_MoveAndCheck(StepperAxis_t axis, u8 positive,
                        u32 steps, u32 freq_hz, float *lost_deg);

/* 供 stm32f4xx_it.c 的 TIM1_CC_IRQHandler 调用，应用代码不要调用 */
void Stepper_IRQHandler(void);

/* 主循环里调用，用于连续旋转时自动续脉冲。不用连续旋转可以不调 */
void Stepper_Loop(void);

#endif /* __STEPPER_H */
