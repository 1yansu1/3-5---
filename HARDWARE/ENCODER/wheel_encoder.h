#ifndef __WHEEL_ENCODER_H
#define __WHEEL_ENCODER_H

#include "sys.h"
#include "pwm.h"        /* 编号直接复用 pwm.h 的 MotorId_t，不另造一套 */

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 四个 JGB37-520 轮子编码器（读圈数 / 读距离 / 读转速）
//
//做的事情只有一件：告诉你【每个轮子转了几圈、滚了多远】。
//让车"走指定距离"、"转指定圈数"的是另一个文件 HARDWARE/MECANUM/mecanum_move.c，
//它调用本文件读圈数，读够了就刹车。本文件不碰电机、不发任何 PWM。
//
//【怎么用】
//     WheelEncoder_Init();                        // 上电初始化一次
//     WheelEncoder_ResetAll();                    // 把四个轮子圈数清零
//
//     float r = WheelEncoder_GetRevs(MOTOR_leftup);      // 左上轮转了几圈
//     float d = WheelEncoder_GetDistanceMM(MOTOR_leftup);// 左上轮滚了多远(mm)
//     float s = WheelEncoder_GetSpeedRPM(MOTOR_leftup, 10);// 转速(转/分)，10ms 前调过一次
//
//     正 = 车往前开的那个方向，负 = 往后。四个轮子都是这个口径，
//     所以前进时四个数应该同时为正、一起变大。
//
//【引脚和解码方式】—— 这一节是整个文件的核心，换引脚前必读
//
//   编码器   轮子位置              驱动板   A 相   B 相   解码方式              占用
//   ------   -------------------   ------   ----   ----   -------------------   --------------
//   E1       左上 MOTOR_leftup     A 路     PC6    PC7    TIM8 硬件正交解码     TIM8
//   E2       左下 MOTOR_leftdown   B 路     PA15   PB3    软件 EXTI（线15/线3） EXTI15_10、EXTI3
//   E3       右下 MOTOR_rightdown  C 路     PA6    PA7    TIM3 硬件正交解码     TIM3
//   E4       右上 MOTOR_rightup    D 路     PB6    PB7    软件 EXTI（线6/线7）  EXTI9_5
//
//   (引脚就是桌面《电机引脚定义表》上的 E1A/E1B ~ E4A/E4B，一个没动。)
//
//【为什么不是四个都走硬件、也不是四个都走软件】—— 两条路都被堵死了
//
//   四个都走硬件不行：STM32 的硬件正交解码要求 A、B 接【同一个定时器的
//   CH1 和 CH2】。四个编码器里，
//        E2（PA15/PB3）唯一能配成对的是 TIM2_CH1/CH2，而 TIM2 的四个通道
//           正好是车的 PWMA~PWMD（PA5/PA1/PA2/PA3），抢走车就跑不起来了；
//        E4（PB6/PB7）唯一能用的是 TIM4_CH1/CH2，而 TIM4 被舵机占了
//           （见 HARDWARE/SERVO/servo.h，TIM4 输出在 PD12/PD13/PD14）。
//   所以只有 E1（TIM8）和 E3（TIM3）能走硬件。
//
//   四个都走软件也不行：外部中断 EXTI 的线号【只认引脚号、不认端口】，
//   八个编码器脚里 PC6 / PA6 / PB6 全是线 6，PC7 / PA7 / PB7 全是线 7，
//   而一条 EXTI 线同时只能挂一个端口。想做也做不出来。
//
//   结论就是只能"两个硬件 + 两个软件"。上表这个分法让线 3 / 15 / 6 / 7
//   各只出现一次，硬件那两路走的是 GPIO 复用（根本不碰 EXTI），互不干扰。
//
//   软件解码的做法和 HARDWARE/STEPPER/stepper_encoder.c 里那套【完全一样】：
//   同样读 EXTI->PR、同样查那张 16 项的 s_quad[] 表、同样 4 倍频。
//   效果和硬件解码一模一样（计数、方向都一致），代价是转速很高时
//   CPU 中断开销变大；轮子这个转速（每分钟几百转）完全没压力。
//
//【四个必须知道的坑】（详细说明见工程根目录《编码器使用说明.txt》）
//
//   1) PA15 / PB3 同时是板载 W25QXX Flash 的片选和时钟脚，也是 JTAG 的
//      JTDI / JTDO。本文件把这两个脚配成普通 GPIO 输入，JTAG 就自动让位了
//      ——STM32F4 上没有 F1 那种 SWJ_CFG 重映射寄存器，不需要写任何
//      "关 JTAG" 的代码，而 SWD 下载（PA13/PA14）完全不受影响。
//      代价只有一个：板载 SPI Flash 以后不能用了。
//   2) PA6 / PA7 同时是 SPI1 的 MISO / MOSI。E3 占了它们，等于 SPI1
//      硬件口整个放弃。本工程没用 SPI1，无影响；以后别再想拿它接东西。
//   3) 步进轴2 的 Z 相是 PD6，和这里的 E4-B（PB6）抢 EXTI 线 6。
//      当前 STEPPER_AXIS_COUNT = 1，PD6 根本不配置，所以没事；
//      哪天把它改成 2，这两处必须二选一。
//   4) HARDWARE/TIMER/timer.c 里用的是 TIM3 中断，和这里的 E3 抢 TIM3。
//      那个文件【不在 Keil 工程里】（PWM.uvprojx 的组列表里没有它），
//      所以现在不冲突；但以后要把它加进工程的话，先改它。
//
//【接线】编码器一般是电机后面引出来的 6 根线：M+ / M- / VCC / GND / A / B。
//       M+ / M- 接驱动板，A / B / VCC / GND 接单片机。
//       【VCC 一定接 3.3V，别接 5V】——接 5V 电机转起来的时候编码器输出
//       也是个 5V 的方波，虽然这几根脚都是 5V 容忍的（手册确认过），
//       但拿 5V 去顶 3.3V 的芯片没有任何好处，接 3.3V 一样能用。
//       GND 必须和单片机共地。
//
//【装好之后怎么确认每圈计数是对的 —— 校准】
//   本文件默认按 JGB37-520 最常见的规格算：
//       11 线编码器 x 30 减速比 x 4 倍频 = 每圈 1320 个计数。
//   但这个规格有好几个版本（11 线 / 13 线，减速比 30 / 45 / 60 / 90 ...），
//   所以【一定要实测一次】。做法很简单，不用改代码：
//       1) 用 main.c 演示里的 "ENCS" 那一项，屏幕上实时显示四个轮子的圈数；
//       2) 在轮子上做个记号，用手慢慢把它【整整转 10 圈】；
//       3) 屏幕上的圈数应该正好是 +10.0。
//          显示 10.0  ->  对，不用管了；
//          显示 5.0   ->  实际每圈计数是本文件的 2 倍，把
//                          ENCODER_GEAR_RATIO 改成 60.0f；
//          显示 20.0  ->  反过来，改成 15.0f；
//          以此类推：新减速比 = 旧减速比 x (10.0 / 屏幕上显示的值)。
//   转动方向也要一起看：如果是 -10.0，说明这一路接反了，
//   把 ENCODER_SIGN_LIST 里对应那个 1 改成 -1（不用动线）。
//////////////////////////////////////////////////////////////////////////////////

/*===================== 1. 编码器规格（换电机只改这一段） =====================*/
/* JGB37-520 编码电机的规格，看电机屁股上印的字或者买的时候的页面 */
#define ENCODER_PPR             11.0f   /* 编码器线数：电机轴每转一圈输出多少个脉冲（单相） */
#define ENCODER_GEAR_RATIO      30.0f   /* 减速比：30 = 电机转 30 圈、输出轴转 1 圈 */
#define ENCODER_MULT            4       /* 倍频数：A、B 的上升沿和下降沿都计数 = 4 倍频 */

/* 输出轴【每转一圈】对应多少个计数。11 x 30 x 4 = 1320 */
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR * ENCODER_GEAR_RATIO * (float)ENCODER_MULT)

/*===================== 2. 轮子尺寸（决定"圈数"怎么换算成"距离"） =====================*/
/* 桌面材料清单里的 80mm 麦克纳姆轮。轮径量的是【带滚子的外径】，
   不是里面那个塑料轮毂。换轮子改这一个数，距离换算自动跟着变。 */
#define WHEEL_DIAMETER_MM       80.0f
#define WHEEL_CIRCUM_MM         (3.14159265f * WHEEL_DIAMETER_MM)   /* 一圈的周长 = 251.33mm */

/*===================== 3. 哪一路方向反了改这里 =====================*/
/* 和 pwm.h 里 MOTOR_xxx_INVERT 是【两件独立的事】：
       MOTOR_xxx_INVERT  管的是电机两根线接反了没有；
       这个表            管的是编码器两根线（A/B）接反了没有。
   1 = 不反（给正转时计数变大），-1 = 反。顺序和 MotorId_t 一致：
       { 左上, 左下, 右下, 右上 }
   判断依据：按 main.c 的 "ENCS" 那一项，把车往前推，四个数都应该是正的。
   哪一个变负，就把对应位置改成 -1。四个一起反就四个都改。 */
/* 2026-09-26 实测（车轮架空跑 FWD）：
      左上 -8.7、左下 -8.7、右下 +7.7、右上 +7.9
   左边两路读出来是负的，说明这两路编码器的 A/B 接反了，
   所以把左上 / 左下改成 -1。以后换电机或重新插过编码器线，
   要照上面第 3 节重新量一遍。 */
#define ENCODER_SIGN_LIST       { -1, -1, 1, 1 }

/*===================== 4. 引脚表（换引脚只改这一段） =====================*/
/* 每一路要填 11 项：
       HARDWARE  1 = 定时器硬件正交解码，0 = 软件 EXTI 解码
       TIM / AF  只有 HARDWARE=1 时用得到，软件那两路填 0 就行
       A_PORT / A_PIN / A_SRC      A 相在哪个口、哪个脚、哪个 PinSource
       B_PORT / B_PIN / B_SRC      B 相同上
       A_EXTILINE / B_EXTILINE     只有 HARDWARE=0 时用得到（EXTI 线号）
   注意 EXTI 线号必须等于引脚号（PA15 -> 线15，PB3 -> 线3），
   这是芯片的死规矩，填错了不进中断。

   还要注意 A_EXTILINE / B_EXTILINE 这两项【只有 HARDWARE=0 的两路才有效】。
   E1、E3 填的是它们引脚本身所属的线号（PC6/PA6 都是线6，PC7/PA7 都是线7），
   这两路走的是硬件定时器，根本不碰 EXTI，所以填什么都不影响，
   留着纯粹是备查。真正会用 EXTI 的只有 E2（线15/线3）和 E4（线6/线7），
   而这两组线号在整个表里各只出现一次，不会撞。 */

/* --- E1：左上（驱动板 A 路）PC6 / PC7 —— TIM8 硬件正交解码 --- */
#define ENCODER_1_HARDWARE      1
#define ENCODER_1_TIM           TIM8
#define ENCODER_1_AF            GPIO_AF_TIM8
#define ENCODER_1_A_PORT        GPIOC
#define ENCODER_1_A_PIN         GPIO_Pin_6
#define ENCODER_1_A_SRC         GPIO_PinSource6
#define ENCODER_1_B_PORT        GPIOC
#define ENCODER_1_B_PIN         GPIO_Pin_7
#define ENCODER_1_B_SRC         GPIO_PinSource7
#define ENCODER_1_A_EXTILINE    EXTI_Line6
#define ENCODER_1_B_EXTILINE    EXTI_Line7

/* --- E2：左下（驱动板 B 路）PA15 / PB3 —— 软件 EXTI（线15 / 线3） --- */
#define ENCODER_2_HARDWARE      0
#define ENCODER_2_TIM           0
#define ENCODER_2_AF            0
#define ENCODER_2_A_PORT        GPIOA
#define ENCODER_2_A_PIN         GPIO_Pin_15
#define ENCODER_2_A_SRC         GPIO_PinSource15
#define ENCODER_2_B_PORT        GPIOB
#define ENCODER_2_B_PIN         GPIO_Pin_3
#define ENCODER_2_B_SRC         GPIO_PinSource3
#define ENCODER_2_A_EXTILINE    EXTI_Line15
#define ENCODER_2_B_EXTILINE    EXTI_Line3

/* --- E3：右下（驱动板 C 路）PA6 / PA7 —— TIM3 硬件正交解码 --- */
#define ENCODER_3_HARDWARE      1
#define ENCODER_3_TIM           TIM3
#define ENCODER_3_AF            GPIO_AF_TIM3
#define ENCODER_3_A_PORT        GPIOA
#define ENCODER_3_A_PIN         GPIO_Pin_6
#define ENCODER_3_A_SRC         GPIO_PinSource6
#define ENCODER_3_B_PORT        GPIOA
#define ENCODER_3_B_PIN         GPIO_Pin_7
#define ENCODER_3_B_SRC         GPIO_PinSource7
#define ENCODER_3_A_EXTILINE    EXTI_Line6
#define ENCODER_3_B_EXTILINE    EXTI_Line7

/* --- E4：右上（驱动板 D 路）PB6 / PB7 —— 软件 EXTI（线6 / 线7） --- */
#define ENCODER_4_HARDWARE      0
#define ENCODER_4_TIM           0
#define ENCODER_4_AF            0
#define ENCODER_4_A_PORT        GPIOB
#define ENCODER_4_A_PIN         GPIO_Pin_6
#define ENCODER_4_A_SRC         GPIO_PinSource6
#define ENCODER_4_B_PORT        GPIOB
#define ENCODER_4_B_PIN         GPIO_Pin_7
#define ENCODER_4_B_SRC         GPIO_PinSource7
#define ENCODER_4_A_EXTILINE    EXTI_Line6
#define ENCODER_4_B_EXTILINE    EXTI_Line7

/*===================== 对外函数 =========================*/
/**
  * 初始化四个编码器。上电调一次。
  * 里面会把 E1/E3 配成定时器编码器接口、E2/E4 配成外部中断，
  * 并打开 EXTI15_10 / EXTI3 / EXTI9_5 三个中断向量。
  * 【注意】调用它之前请先调 Motor_Init()，让车先处于刹车状态，
  *          免得初始化到一半电机自己转起来，圈数就脏了。
  */
void WheelEncoder_Init(void);

/**
  * 读某个轮子从上电（或上次清零）到现在的【计数】，带符号。
  * 正 = 车往前开的那个方向。已经按 ENCODER_SIGN_LIST 取过反了。
  * 每圈 = ENCODER_COUNTS_PER_REV 个计数（默认 1320）。
  */
s32 WheelEncoder_GetCount(MotorId_t id);

/**
  * 读某个轮子转了几圈（带小数）。
  * 正 = 车往前，负 = 往后。
  */
float WheelEncoder_GetRevs(MotorId_t id);

/**
  * 读某个轮子滚了多远，单位毫米（带小数）。
  * = 圈数 x WHEEL_CIRCUM_MM。
  * 【只对前进 / 后退 / 横移是准的】斜着走的时候麦轮的轮子转速和车身
  * 实际位移不是一回事（滚子在打滑），这个数会偏大，别拿它当里程表用。
  */
float WheelEncoder_GetDistanceMM(MotorId_t id);

/**
  * 读某个轮子的转速，单位【转/分】。
  * 内部是"这次的计数 - 上次调用时的计数"，所以要周期性调用，
  * period_ms 填两次调用之间隔了多少毫秒（比如放 10ms 定时里就填 10）。
  * 第一次调用因为还没有"上次"，返回 0。
  */
float WheelEncoder_GetSpeedRPM(MotorId_t id, u32 period_ms);

/**
  * 把某个轮子当前位置当作零点（圈数、距离都归零）。
  * 只影响读出来的数，不动电机。
  */
void WheelEncoder_ResetCount(MotorId_t id);

/* 四个轮子一起清零。做闭环动作之前先调一次，屏幕上的数才好看 */
void WheelEncoder_ResetAll(void);

/**
  * 编码器 A/B 的外部中断处理（软件解码那两路：E2 的 PA15/PB3、E4 的 PB6/PB7）。
  * 【给 stm32f4xx_it.c 转发用，别自己调】
  * 里面只读一次 EXTI->PR，只处理自己那四条线（3/6/7/15），
  * 所以从 EXTI15_10_IRQHandler、EXTI9_5_IRQHandler、EXTI3_IRQHandler
  * 三个地方都调它，既安全也不会重复计数。
  */
void WheelEncoder_ExtiIRQHandler(void);

#endif
