/**
  ******************************************************************************
  * @file    stepper_config.h
  * @brief   ZDT X42S 第二代闭环步进电机（两轴，脉冲控制）总配置文件
  ******************************************************************************
  * 【改引脚、改参数只动这一个文件】其它 .c 文件全部按这里的宏自动适配。
  *
  * 【2026-10-31 换电机】现在换成 ZDT X42S 第二代闭环步进电机（两台）。
  *   X42S 是“脉冲 + 方向”一体机，编码器在电机内部，板上只引出
  *   脉冲/通讯口，没有 MS42CG 那种 A/B/Z/PWM 编码器输出。所以：
  *     - 两轴都用 STM32 的脉冲控制：轴1 ST1=PA8(TIM1_CH1)、DIR1=PC0；
  *       轴2 ST2=PE11(TIM1_CH2)、DIR2=PC4；
  *     - EN1/EN2 不接：X42S 菜单 En=Hold，默认一直使能；
  *     - 不接外部编码器：STEPPER_ENCODER_ENABLE = 0；
  *     - X42S 默认 MStep=16，200*16=3200 脉冲/圈，和 STEP_PULSES_PER_REV 一致；
  *     - X42S 的 Stp/Dir 输入支持 3.3~24V，STM32 3.3V 直接接；
  *     - 每台 V+ 接 12V/24V（3A 以上），GND 与 STM32 共地，Com 不接；
  *       R/A/H、T/B/L 是串口/限位口，本工程用脉冲控制，不接。
  *
  *   【重要】X42S 没有外部 A/B/Z/PWM 输出，下面第 3~5 节的编码器配置
  *   是旧 MS42CG 留下的；STEPPER_ENCODER_ENABLE=0 时不会初始化这些引脚，
  *   也不会读外部编码器，保留代码只是为了以后换回老电机时能直接用。
  *
  * 一、硬件组成（下面是旧 MS42CG/D36A，保留作参考；当前 X42S 见上面的新说明）
  *   MS42CG : 42 步进电机 + MT6816 磁编码器（输出 A/B/Z/PWM 四种信号）
  *   D36A   : 步进电机驱动器（STEP / DIR / EN 接口）
  *   主控   : STM32F407VET6（LQFP100）
  *
  * 二、接线表（本工程选定的引脚，已避开全部板载外设）
  *
  *   ① STM32 -> D36A 驱动板（步进信号）
  *   +---------------+-----------+-----------+-----------------+
  *   | STM32 信号     | 轴1 引脚   | 轴2 引脚   | D36A 板丝印      |
  *   +---------------+-----------+-----------+-----------------+
  *   | STEP 脉冲输出  | PA8       | PE11      | ST1  / ST2      |
  *   | DIR  方向输出  | PC0       | PC4       | DIR1 / DIR2     |
  *   | 使能（X42S 不接）| 不接      | 不接      | EN1  / EN2      |
  *   +---------------+-----------+-----------+-----------------+
  *   - STEP 由 TIM1 的输出比较通道直接产生（TIM1_CH1=PA8，TIM1_CH2=PE11）。
  *     【不能随便换引脚】STEP 必须挂在定时器的比较输出通道上，而 TIM1 的
  *     可用通道只有 PA8 / PA9 / PA10 / PA11 / PE11 / PE13 / PE14，
  *     其中 PA9、PA10 被串口 1 占了，剩下的见第 四 节说明。
  *   - 驱动板丝印是 ST / DIR / EN 加 1、2 后缀：1 = 轴1，2 = 轴2，别接串了。
  *     当前 STEPPER_AXIS_COUNT = 2，两台 X42S 的 Stp/Dir 都要接；EN 不接。
  *   - X42S 菜单 En=Hold，EN 不接；旧 D36A 才需要把 EN1 接 3.3V。
  *     驱动器一直处于使能状态，电机停转时仍然通电锁轴、微微发热，这是正常的。
  *   - VIN 接外部 12V。电机电源、驱动板、主控的 GND 必须全部连在一起，
  *     不共地会导致电机乱转或不动（而且万用表查不出来）。
  *
  *   【2026-10-31】下面这张表是旧 D36A/MS42CG 的接法，保留作参考；
  *   X42S 的 ST/DIR 引脚位置相同，但 EN 不接、没有外部编码器，
  *   电源/Com 按上面 2026-10-31 的说明接。
  *
  *   ② 编码器（MS42CG 引出线，不经过驱动板，直接接 STM32）
  *   +---------------+-----------+-----------+
  *   | 编码器信号     | 轴1 引脚   | 轴2 引脚   |
  *   +---------------+-----------+-----------+
  *   | A             | PB10      | PD12      |
  *   | B             | PB11      | PD13      |
  *   | PWM           | PB8       | PB9  (见下)|
  *   | Z             | PD5       | PD6       |
  *   | VCC           | 3.3V      | 3.3V      |
  *   | GND           | GND       | GND       |
  *   +---------------+-----------+-----------+
  *   - 编码器 VCC 必须接 3.3V！接 5V 会烧 STM32 的 IO。
  *   - Z 和 PWM 不接也能转，只是少了两项功能：
  *         不接 Z    -> 没法统计转了多少圈
  *         不接 PWM  -> 上电时不知道转子停在哪，找不到绝对零点
  *   - 【轴2 的 PWM 用不了】PWM 测角要求两个通道在同一个定时器上，
  *     而本板能用的定时器只剩 TIM10（只有 1 个通道）和 TIM11（1 个通道），
  *     凑不到一起。轴2 的 PWM 需要另外写代码支持，当前只保证轴1。
  *     当前外部编码器已关（STEPPER_ENCODER_ENABLE=0），所以实际不受影响。
  *
  *   【A/B 为什么改成"软件 EXTI 正交解码"】
  *   STM32 的硬件正交解码接口必须用同一个定时器的 CH1+CH2 成对输入，
  *   而本板能凑出成对通道的定时器（TIM2/TIM3/TIM4/TIM8）全被车用掉了，
  *   剩下能用的 TIM1 要给 STEP、TIM10/TIM11 各自只有 1 个通道，
  *   凑不出 CH1+CH2，所以只能改成软件解码：
  *     A、B 各接一个外部中断引脚，上升沿和下降沿都触发，
  *     进中断后读出 A/B 的新电平，用状态表查出这次该 +1 还是 -1。
  *   代价：电阻/电机附近干扰大时可能多记或漏记，高速时 CPU 中断开销变大。
  *   好处：一个定时器都不占，把 TIM3/TIM4/TIM8 完整让给车用。
  *   计数仍然是 4 倍频（每圈 4000 个计数），所以 STEPPER_ENCODER_COUNTS_PER_REV
  *   和角度换算都不用改。
  *
  *   ③ 不需要接线的：按键 PA0（WK_UP）、LED2 PA1 都是板载的。
  *
  * 三、为什么引脚要这么选？【两类冲突叠加，重要！】
  *
  *   冲突来源一：本板（407VET6 Mini）已经焊死的外设
  *     PA0                  按键 WK_UP
  *     PA1                  LED
  *     PA15,PB3,PB4,PB5     板载 SPI Flash W25QXX（片选/SCK/MISO/MOSI）
  *     PB1,PB12~PB15,PC5    板载 TFT 屏接口
  *     PC8~PC12,PD2         板载 SD 卡（SDIO）
  *     PC14,PC15            32.768kHz 晶振
  *     PA6                  本工程原舵机 PWM（TIM3_CH1），按要求保留不动
  *     PA9,PA10             串口 1（printf），波特率 115200
  *     PA13,PA14            SWD 下载口
  *
  *   冲突来源二：同一块板子上还要跑车（4 路 D24A + 编码器电机）
  *     PWMA~PWMD  = PA0~PA3      AIN1/AIN2 = PC13/PC1
  *     E1A/E1B    = PC6/PC7      BIN1/BIN2 = PB12/PB13
  *     E2A/E2B    = PA15/PB3     CIN1/CIN2 = PB0/PB1
  *     E3A/E3B    = PA6/PA7      DIN1/DIN2 = PC2/PC3
  *     E4A/E4B    = PB6/PB7      STBY = 3.3V
  *
  *   两类合起来，本工程原来用的引脚几乎全军覆没：
  *     STEP PC6/PC7   -> 撞车的 E1A/E1B
  *     编码器 PB6/PB7 -> 撞车的 E4A/E4B
  *     PWM  PA2/PA3   -> 撞车的 PWMC/PWMD
  *     （原来想过的备选 PC8/PC9 也不行——板载 SD 卡占了 PC8~PC12）
  *
  *   把上面两张表全部刨掉之后，真正空闲的引脚只剩：
  *     PA4 PA5 PA8 PA11 PA12 | PB2 PB8 PB9 PB10 PB11 | PC0 PC4
  *     PD3~PD15 | PE0~PE15
  *   本工程用到的引脚全部从这个集合里挑。
  *
  *   还有三个坑：
  *     1) 【2026-09-26 更正】原来这里写"PE9 在 LQFP100 封装上不存在"，
  *        是错的。PE9 在 100 脚的芯片上是有的（第 40 脚），可以当普通 IO 用。
  *        当初会写错，是因为原理图符号是全系列共用的，看着像没引出来。
  *     2) PB3/PB4/PA15 同时是 JTAG 的 JTDO/NJTRST/JTDI，也是板载 Flash 的
  *        时钟/片选。本工程不用它们；不过【现在 PA15/PB3 已经被车拿去当
  *        左下轮的 E2 编码器了】。那是安全的，不需要写"关 JTAG"的代码 ——
  *        STM32F4 没有 F1 上那个 SWJ_CFG 重映射寄存器，把引脚配成普通 GPIO
  *        就等于让它从 JTAG 上让位，SWD 下载（PA13/PA14）不受影响。
  *        代价只有一个：板载 W25QXX Flash 从此不能用。
  *     3) PD0/PD1 是外部晶振脚，也别碰。
  *
  * 四、定时器分配【换引脚前必读这一节】
  *
  *   本工程用：
  *     TIM1  : 双通道比较翻转输出，产生 STEP 脉冲
  *             CH1=PA8（轴1）、CH2=PE11（轴2）
  *             选 TIM1 是因为它和原来用的 TIM8 一样是【高级定时器、4 个通道】，
  *             改过来之后 stepper.c 里"一个定时器两通道一个中断"的脉冲引擎，
  *             以及 BDTR 的 MOE 主输出使能，逻辑一行都不用变。
  *     TIM10 : 轴1 的 PWM 占空比测量（CH1=PB8，双边沿捕获，1MHz 计数）
  *     TIM11 : 轴2 的 PWM 占空比测量（CH1=PB9）——当前代码架构只支持
  *             一个定时器带两个通道，轴2 这条要另外改代码，暂不可用。
  *     TIM4  : 舵机（本工程原有；原来是 TIM3_CH1 -> PA6，而 PA6 正好是
  *             车的 E3A，所以整套舵机换到了 TIM4 -> PD12~PD14，
  *             详见 HARDWARE/SERVO/servo.h）
  *
  *   【关键：TIM3/TIM4/TIM8 全部留给车，本工程一律不碰】
  *   车的 E1A/E1B = PC6/PC7 正好是 TIM8_CH1/CH2，
  *   车的 E3A/E3B = PA6/PA7 正好是 TIM3_CH1/CH2，
  *   车的 E4A/E4B = PB6/PB7 正好是 TIM4_CH1/CH2。
  *   如果车那边用硬件正交解码，这三个定时器就全归车。
  *   所以本工程的编码器干脆不用硬件解码（见第 ② 节），绕开这三个定时器，
  *   无论车怎么实现都不会打架。
  *
  *   【2026-09-26 车那边定下来了，把这一节补全】
  *   车的四个轮子编码器最后是这么分的：
  *     E1（左上 PC6/PC7）-> TIM8 硬件正交解码    ← TIM8 归车了
  *     E3（右下 PA6/PA7）-> TIM3 硬件正交解码    ← TIM3 归车了
  *     E2（左下 PA15/PB3）、E4（右上 PB6/PB7）-> 外部中断软件解码
  *   所以从今天起：TIM8 和 TIM3 【归车，本工程绝对不能再碰】；
  *                 TIM4 还是舵机的（PD12~PD14），也动不得；
  *                 TIM7 被车拿去做 1ms 系统心跳了，同样别打它的主意。
  *   还有一条要记着：E4 的 A 相 PB6 和轴2 编码器的 Z 相 PD6 都落在
  *   EXTI 线 6 上（EXTI 的线号只认引脚号、不认端口）。【现在
  *   STEPPER_ENCODER_ENABLE = 0，PD6 根本不配置，所以没冲突】；
  *   哪天要把轴2 打开（改成 2），这条线只能二选一。
  *
  *   其它定时器为什么用不了：
  *     TIM2 / TIM5 : 可用通道落在 PA0~PA3、PA15、PB3 上，全是车的地盘
  *     TIM9        : 只有 PA2/PA3 一组引脚且无重映射，撞车的 PWMC/PWMD
  *     TIM12/13/14 : PB14/PB15 是板载屏、PA6/PA7 是车，全被占
  *     TIM6 / TIM7 : 基本定时器，没有输出引脚
  ******************************************************************************
  */
#ifndef __STEPPER_CONFIG_H
#define __STEPPER_CONFIG_H

#include "sys.h"

/*========================= 1. 实际接了几个电机 =========================*/
/**
  * 1 = 只接轴1（轴2 的引脚不初始化，不接线也不会报错）
  * 2 = 两个 X42S 都接（当前）
  */
#define STEPPER_AXIS_COUNT          2

/**
  * 1 = 使用外部编码器（旧 MS42CG 的 A/B/Z/PWM）
  * 0 = 不使用外部编码器（当前 X42S：编码器在电机内部，板上没有引出）
  *
  * 改成 0 后 Stepper_Init() 不会初始化 stepper_encoder.c 里的引脚，
  * PB10/PB11/PD5/PB8/PD12/PD13/PD6/PB9 全部空出来；
  * Stepper_MoveAndCheck() 也不再读外部编码器，*lost_deg 固定写 0。
  */
#define STEPPER_ENCODER_ENABLE      0

#if (STEPPER_AXIS_COUNT < 1) || (STEPPER_AXIS_COUNT > 2)
#error "STEPPER_AXIS_COUNT 只能是 1 或 2"
#endif

/*========================= 2. STEP / DIR 引脚 =========================*/
/* STEP 由 TIM1 的输出比较通道直接产生，所以配成复用推挽输出 */
#define STEPPER_STEP_TIM            TIM1
#define STEPPER_STEP_AF             GPIO_AF_TIM1
#define STEPPER_STEP_IRQn           TIM1_CC_IRQn
#define STEPPER_STEP_CLK_HZ         168000000u  /* TIM1 挂在 APB2，时钟 168MHz */

/**
  * 时基预分频：168MHz / 168 = 1MHz，也就是计数器每 1us 加 1。
  *
  * 【为什么从 1680 改成了 168】原来分频到 100kHz（每 10us 加 1），
  * 驱动到 5000Hz 时翻转间隔只剩 10 个计数，再往上就没法分了——
  * 计数器只有 16 位，间隔最小 1，但间隔太小中断根本来不及响应。
  * 而且间隔是整数，10us 一档太粗，频率越高误差越大。
  * 分频到 1MHz 后同样发 5000Hz，间隔是 100 个计数，分辨率高 10 倍，
  * 频率才能做得又高又准。
  *
  * 代价是最低频率从 0.76Hz 抬到了 7.6Hz（16 位计数器 x 1MHz 的极限），
  * 见下面的 STEPPER_MIN_FREQ_HZ。
  */
#define STEPPER_STEP_PSC_DIV        168u

/**
  * 计数器实际的计数频率（Hz）。【算翻转间隔必须用这个数，不能用上面的时钟频率！】
  * 曾经踩过的坑：这里写成 168MHz（也就是 STEPPER_STEP_CLK_HZ）去算间隔，
  * 结果算出来的间隔大了 STEPPER_STEP_PSC_DIV 倍，
  *   1) 低于"1MHz / 65535 / 2"的频率因为间隔超过 65535（TIM1 是 16 位）
  *      被直接判为非法，一个脉冲都发不出去；
  *   2) 高于它的频率虽然能发，但实际速度只有设定值的 1/PSC_DIV。
  * 原厂 WHEELTEC 工程用的是 STEPPER_TIMER_TICK_HZ = 100000，也是同样的道理。
  */
#define STEPPER_STEP_TICK_HZ        (STEPPER_STEP_CLK_HZ / STEPPER_STEP_PSC_DIV)

#define STEPPER_STEP_PORT_LIST      { GPIOA,                    GPIOE                    }
#define STEPPER_STEP_PIN_LIST       { GPIO_Pin_8,               GPIO_Pin_11              }
#define STEPPER_STEP_PINSRC_LIST    { GPIO_PinSource8,          GPIO_PinSource11         }

/* DIR 是普通推挽输出，任意空闲 IO 都行 */
#define STEPPER_DIR_PORT_LIST       { GPIOC,                    GPIOC                    }
#define STEPPER_DIR_PIN_LIST        { GPIO_Pin_0,               GPIO_Pin_4               }
/**
  * DIR 引脚输出什么电平时算"正转"。
  * 电机相线接法不同会导致实际转向相反，如果发现正转指令下去电机反转，
  * 把对应轴的值改成 1 即可（1 = 高电平为正转，0 = 低电平为正转）。
  */
#define STEPPER_DIR_POSITIVE_LIST   { 0,                        0                        }

/*========================= 3. 编码器 A/B 引脚 =========================*/
/* 【2026-10-31】下面第 3~5 节是旧 MS42CG 的外部编码器配置。
   X42S 的编码器在电机内部，没有 A/B/Z/PWM 输出；
   STEPPER_ENCODER_ENABLE = 0 时这些引脚不会被初始化，配置仅作参考。 */
/**
  * 【本工程用软件 EXTI 方式解码 A/B，不用定时器的硬件正交解码模式】
  *
  * 硬件正交解码必须占用同一个定时器的 CH1 + CH2，而这块板子上这种成对的
  * 通道全被占完了（详见文件头第三节）：
  *     TIM2 / TIM5 -> PA0~PA3   车的 PWMA~PWMD
  *     TIM3        -> PA6/PA7   舵机 + 车的 E3A/E3B
  *     TIM4        -> PB6/PB7   车的 E4A/E4B
  *     TIM8        -> PC6/PC7   车的 E1A/E1B
  *     TIM9        -> PA2/PA3   车的 PWMC/PWMD
  * TIM1 的 CH1+CH2 虽然空着，但 STEP 脉冲已经占了 TIM1，不能再抢。
  * 与其冒险去动车的引脚，不如软件解码：A/B 各接一条外部中断线，
  * 每来一个边沿查表加/减。效果和硬件解码完全一样，同样是 4 倍频。
  *
  * 【代价】每次跳变进一次中断，转速高时 CPU 占用明显升高。
  *   MS42CG 是 1000 线，4 倍频 = 每圈 4000 次中断。
  *     300 转/分（5 圈/秒）->  2 万次/秒，轻松
  *    1000 转/分（16.7 圈/秒）-> 6.7 万次/秒，没问题
  *    3000 转/分（50 圈/秒）-> 20 万次/秒，已是 F407 的极限
  *   实际使用建议把转速控制在 1000 转/分以内。
  *
  * 【想换回硬件解码】把下面的 ENCODER_AB_SOFTWARE 改成 0 即可，
  *   代码里两套实现都在，但那样必须先把车占用的引脚腾出来。
  */
#define ENCODER_AB_SOFTWARE         1

/* --- 软件解码模式（当前使用）：A/B 各接一条外部中断线 --- */
#define ENCODER_A_PORT_LIST         { GPIOB,                    GPIOD                    }
#define ENCODER_B_PORT_LIST         { GPIOB,                    GPIOD                    }
#define ENCODER_A_PIN_LIST          { GPIO_Pin_10,              GPIO_Pin_12              }
#define ENCODER_B_PIN_LIST          { GPIO_Pin_11,              GPIO_Pin_13              }
#define ENCODER_A_PINSRC_LIST       { GPIO_PinSource10,         GPIO_PinSource12         }
#define ENCODER_B_PINSRC_LIST       { GPIO_PinSource11,         GPIO_PinSource13         }
#define ENCODER_A_EXTIPORT_LIST     { EXTI_PortSourceGPIOB,     EXTI_PortSourceGPIOD     }
#define ENCODER_B_EXTIPORT_LIST     { EXTI_PortSourceGPIOB,     EXTI_PortSourceGPIOD     }
#define ENCODER_A_EXTILINE_LIST     { EXTI_Line10,              EXTI_Line12              }
#define ENCODER_B_EXTILINE_LIST     { EXTI_Line11,              EXTI_Line13              }
/* 4 条线都落在 EXTI10~15，共用这一个中断向量 */
#define ENCODER_AB_IRQn             EXTI15_10_IRQn

/* --- 硬件正交解码模式（当前未启用，仅作切回时备用）--- */
/**
  * A 接定时器 CH1、B 接 CH2，两者必须是同一个定时器。
  * 计数器位宽：TIM2/TIM5 是 32 位，其余都是 16 位。写错了位置会算错，别改错。
  */
#define ENCODER_TIM_LIST            { TIM4,                     TIM1                     }
#define ENCODER_TIM_BITS_LIST       { 16,                       16                       }
#define ENCODER_AF_LIST             { GPIO_AF_TIM4,             GPIO_AF_TIM1             }

/**
  * 编码器计数方向符号（1 或 -1）。
  * 如果发现"电机正转时读到的角度反而变小"，把对应轴改成 -1。
  */
#define STEPPER_ENCODER_SIGN_LIST           { 1,                        1                        }

/* MS42CG 的 A/B 是 1000 线，stm32 四倍频后每圈 4000 个计数（0.09 度） */
#define STEPPER_ENCODER_COUNTS_PER_REV      4000

/*========================= 4. 编码器 Z 引脚 =========================*/
/**
  * Z 信号每圈一个脉冲，接到外部中断，用来数圈和对准机械零点。
  * 两条线都落在 EXTI5/6，共用 EXTI9_5_IRQn 这一个向量（和原来一样）。
  */
#define ENCODER_Z_PORT_LIST         { GPIOD,                    GPIOD                    }
#define ENCODER_Z_PIN_LIST          { GPIO_Pin_5,               GPIO_Pin_6               }
#define ENCODER_Z_PINSRC_LIST       { GPIO_PinSource5,          GPIO_PinSource6          }
#define ENCODER_Z_EXTIPORT_LIST     { EXTI_PortSourceGPIOD,     EXTI_PortSourceGPIOD     }
#define ENCODER_Z_EXTILINE_LIST     { EXTI_Line5,               EXTI_Line6               }
#define ENCODER_Z_IRQn              EXTI9_5_IRQn

/*========================= 5. 编码器 PWM 引脚 =========================*/
/**
  * MT6816 还有一路约 1kHz 的 PWM 输出，占空比直接对应转子的绝对角度：
  *     角度 = 高电平时间 / 周期 * 360
  * 好处是上电瞬间就知道转子在哪，不需要找零点。
  * 本工程用"同一个定时器的两个通道 + 双边沿捕获"来测，
  * 所以两路 PWM 只占 2 个引脚，也不用配置从模式，简单可靠。
  */
/**
  * 【当前只支持轴1】原来的 TIM9 被车的 PWMC/PWMD 占了，改用 TIM10。
  * 但 TIM10/TIM11 都是单通道定时器，装不下"一个定时器两个通道"的测法，
  * 所以轴2 的 PWM 暂时读不了（TIM11 虽在 PB9，但代码结构要改才能支持）。
  * 只跑轴1 的话完全没影响。详见文件头第二节。
  */
#define ENCPWM_TIM                  TIM10
#define ENCPWM_AF                   GPIO_AF_TIM10
#define ENCPWM_IRQn                 TIM1_UP_TIM10_IRQn   /* TIM10 的中断向量和 TIM1_UP 共用 */
#define ENCPWM_TICK_HZ              1000000u    /* 计数频率 1MHz，即 1us 一个数 */
#define ENCPWM_PSC                  (168 - 1)   /* 168MHz / 168 = 1MHz（TIM10 挂 APB2） */

#define ENCPWM_PORT_LIST            { GPIOB,                    GPIOB                    }
#define ENCPWM_PIN_LIST             { GPIO_Pin_8,               GPIO_Pin_9               }
#define ENCPWM_PINSRC_LIST          { GPIO_PinSource8,          GPIO_PinSource9          }
#define ENCPWM_CHANNEL_LIST         { TIM_Channel_1,            TIM_Channel_2            }

/*========================= 6. 电机与驱动参数 =========================*/
/**
  * 细分值：旧 D36A 看拨码开关，当前 X42S 看屏幕菜单 MStep，两边必须一致！
  * 1.8 度步进电机整步 200 步/圈：
  *     细分 16 -> 200*16 = 3200 个脉冲转一圈（新手建议先用 16）
  *     细分 32 -> 200*32 = 6400 个脉冲转一圈
  *
  * 【想让电机更快，改细分比改频率更划算】同样的脉冲频率下，细分越小转得越快：
  *     细分 16 + 12000Hz -> 12000/3200 = 3.75 圈/秒 = 225 圈/分
  *     细分  8 + 12000Hz -> 12000/1600 = 7.5  圈/秒 = 450 圈/分（直接快一倍）
  * 因为细分越小每圈要的脉冲越少。代价是转动没那么平滑、噪音大一些。
  *
  * 【改这里必须同时改驱动器拨码！】只改这个常量不动拨码，程序以为转了 5 圈
  * 其实转了 10 圈（或 2.5 圈），圈数和角度全错，编码器核对也会报一大笔偏差。
  * X42S 在菜单里改 MStep，改完拿"转 1 圈"实测一下再往下用。
  */
/* 【2026-10-31】X42S 屏幕菜单里的 MStep 也设为 16（默认值），
   200 * 16 = 3200 脉冲/圈，和下面 STEP_PULSES_PER_REV 一致。
   改了 X42S 菜单里的 MStep，这里必须一起改，否则圈数/角度全错。 */
#define STEPPER_MICROSTEP           16U

/* 电机转一圈需要的 STEP 脉冲数（自动算，不用改） */
#define STEP_PULSES_PER_REV         (200U * STEPPER_MICROSTEP)

/*
 * STEP 脉冲的频率范围（Hz）。频率越大转得越快。
 *
 * 速度换算：每秒转的圈数 = 频率 / STEP_PULSES_PER_REV
 *   5000Hz  / 3200 = 1.56 圈/秒 =  94 圈/分
 *   12000Hz / 3200 = 3.75 圈/秒 = 225 圈/分
 *   20000Hz / 3200 = 6.25 圈/秒 = 375 圈/分
 *
 * 【下限 10Hz】不是不想更低，是 16 位计数器 + 1MHz 时基的物理极限：
 *   10Hz 对应的翻转间隔 = 1MHz / (2*10) = 50000，再低就超过 65535 装不下了。
 *   10Hz 也就 0.19 圈/分，实际用不到这么慢。
 *
 * 【上限 20000Hz】是软件允许的上限，不代表电机真能转到。
 *   电机能跟多快由"驱动器电压、电流设定、负载、细分"共同决定，
 *   没有加减速的话大约 5~8kHz 就到头了（再快只会嗡嗡响不转）。
 *   要跑到 20kHz 必须配合下面的加减速参数，见第 8 节。
 */
#define STEPPER_MIN_FREQ_HZ         10U
#define STEPPER_MAX_FREQ_HZ         20000U

/*========================= 7. 闭环参数 =========================*/
/* 到位容差（编码器计数）。2 个计数 = 0.18 度。调小更准，但会多调几轮 */
#define CL_TOLERANCE_COUNTS         2
/* 闭环调节周期（毫秒），每隔这么久根据误差补发一次脉冲 */
#define CL_PERIOD_MS                2U
/* 最多调节几轮。超过这个轮数还没进入容差就报错放弃（一般是堵转或编码器坏） */
#define CL_MAX_ROUNDS               10U
/* 每轮最多补发多少脉冲，防止编码器没接时误差恒定、算出天文数字 */
#define CL_MAX_STEPS_PER_ROUND      (STEP_PULSES_PER_REV * 20U)
/*
 * 每轮等脉冲发完的超时时间（毫秒）不写死，由 Stepper_TimeoutOf() 按
 * "这一轮要发多少脉冲、什么频率"算出来：
 *     超时 = 理论耗时 x CL_TIMEOUT_FACTOR + CL_TIMEOUT_MARGIN_MS
 *
 * 【为什么不能写死】这里曾经是固定的 3000（毫秒）。而转一圈要发 3200 个脉冲，
 * 1000Hz 下要 3.2 秒 > 3.0 秒，于是每转一圈都在还差 200 个脉冲时被判超时、
 * 强制停车，实际只转了 337.5 度（少 22.5 度）。
 *
 * 而且频率越低被截掉的越多：500Hz 转一圈要 6.4 秒，3 秒就超时停车，
 * 只发出去 1500 个脉冲，实际少转 191 度（半圈还多）。
 * 所以这个超时值必须跟着"本轮脉冲数 / 频率"走，不能拍脑袋定一个数。
 */
#define CL_TIMEOUT_FACTOR           2U      /* 理论耗时的倍数，留够余量 */
#define CL_TIMEOUT_MARGIN_MS        1000U   /* 再额外加一点固定余量（毫秒） */

/*========================= 8. 加减速参数 =========================*/
/*
 * 【为什么必须要加减速】
 * 步进电机从静止开始，能"直接"跟上的最高频率叫启动频率（pull-in rate）。
 * 超过这个频率直接发脉冲，转子跟不上旋转磁场，只会原地抖着嗡嗡响、
 * 一个整步都不走——这就是"堵转"。42 步进 + 16 细分，启动频率通常只有
 * 1~3kHz，而我们要跑到 12kHz 以上，所以必须慢慢升上去。
 *
 * 做法是最朴素的梯形斜坡：起步用 STEPPER_START_FREQ_HZ，
 * 在加速段里线性升到目标频率，匀速跑一段，再线性降回起步频率。
 * 减速同样重要——高速下突然停，转子会因为惯性冲过头而丢步。
 *
 * 频率更新由主循环每 STEPPER_RAMP_TICK_MS 毫秒做一次
 * （Stepper_RunRamped() 里），改的是定时器的翻转间隔，
 * 下一次翻转就生效，脉冲串中间没有停顿。
 */

/*
 * 起步频率（Hz）。电机静止时能直接跟上的频率，取小了只是加速慢点，
 * 取大了会在一开始就堵转。听声音调：起步瞬间如果"嗡"一声不走，就往下调。
 */
#define STEPPER_START_FREQ_HZ       3000U
/* 轴1（机械臂上下）单独用更低起步频率和更长加速段，避免大行程启停抖车 */
#define STEPPER_START_FREQ_AXIS1_HZ 1500U
#define STEPPER_AXIS1_RAMP_MAX_REVS 2U

/* 每隔多少毫秒重算一次频率。越小斜坡越平滑，但主循环占用越多 */
#define STEPPER_RAMP_TICK_MS        2U

/*
 * 一次运动少于这么多脉冲就不做加减速，直接用目标频率。
 * 因为加速段和减速段各自要占掉三分之一的行程，太短的运动根本铺不开斜坡，
 * 强行做反而会在还没升上去时就开始降。
 */
#define STEPPER_RAMP_MIN_PULSES     200U

#endif /* __STEPPER_CONFIG_H */
