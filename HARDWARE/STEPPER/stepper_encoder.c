/**
  ******************************************************************************
  * @file    stepper_encoder.c
  * @brief   MS42CG 编码器（A/B 正交 + Z 索引 + PWM 绝对角度）读取的实现
  ******************************************************************************
  * 本文件移植自 WHEELTEC 云台工程的 bsp_encoder.c / bsp_encoder_pwm.c，
  * 由 HAL 库改写为标准外设库（StdPeriph），并把 PWM 测角改成了
  * "单通道双边沿捕获"，好处是两路 PWM 只占一个定时器的两个通道、
  * 而且不需要配置从模式，代码短很多。
  * 原理说明见 stepper_encoder.h 文件头。
  ******************************************************************************
  */
#include "stepper_encoder.h"

#define ENCODER_AXIS_MAX            2U

/*====================== 编码器 A/B（正交解码） ======================*/
typedef struct
{
    u32 zero_raw;               /* 清零时的原始计数值 */
    s32 speed_last_count;       /* 上次测速时的计数值 */
    volatile s32 z_count;       /* 圈数：正转越过 Z 加一，反转越过 Z 减一 */
    volatile s32 count_at_z;    /* 最近一次 Z 时刻的计数 */
#if ENCODER_AB_SOFTWARE
    volatile s32 quad_count;    /* 软件解码累加出来的计数，代替硬件定时器的 CNT */
    volatile u8  quad_state;    /* 上一次读到的 A/B 电平，(A<<1)|B，只有 2 位 */
    volatile s8  last_dir;      /* 最近一次 A/B 跳变的方向，+1 或 -1 */
#endif
} EncoderState_t;

static EncoderState_t s_enc[ENCODER_AXIS_MAX];

/*====================== PWM 绝对角度（双边沿捕获） ======================*/
typedef struct
{
    u16 rise;                   /* 最近一次上升沿的计数值 */
    u16 high;                   /* 高电平持续了几个计数（下降沿时算出） */
    u16 period;                 /* 一个完整周期的计数（上升沿时算出，1ms 就是 1000） */
    volatile u32 seq;           /* 每凑齐一组"周期 + 高电平"就加一 */
    u32 last_seq;               /* 上次读走时的 seq，用来判断有没有新数据 */
    u8  have_rise;              /* 是否已经抓到一个上升沿（第一次的周期不准，丢弃） */
} EncPwmState_t;

static EncPwmState_t s_pwm[ENCODER_AXIS_MAX];

/*====================== 引脚表（全部来自 stepper_config.h） ======================*/
#if !ENCODER_AB_SOFTWARE
/* --- 只有硬件正交解码模式才用得到 --- */
static TIM_TypeDef *const s_enc_tim [ENCODER_AXIS_MAX] = ENCODER_TIM_LIST;
static const u8           s_enc_bits[ENCODER_AXIS_MAX] = ENCODER_TIM_BITS_LIST;
static const u8           s_enc_af  [ENCODER_AXIS_MAX] = ENCODER_AF_LIST;
#endif

/* --- 两种模式都要用 --- */
static GPIO_TypeDef *const s_enc_aport[ENCODER_AXIS_MAX] = ENCODER_A_PORT_LIST;
static GPIO_TypeDef *const s_enc_bport[ENCODER_AXIS_MAX] = ENCODER_B_PORT_LIST;
static const u16           s_enc_apin [ENCODER_AXIS_MAX] = ENCODER_A_PIN_LIST;
static const u16           s_enc_bpin [ENCODER_AXIS_MAX] = ENCODER_B_PIN_LIST;
static const u8            s_enc_asrc [ENCODER_AXIS_MAX] = ENCODER_A_PINSRC_LIST;
static const u8            s_enc_bsrc [ENCODER_AXIS_MAX] = ENCODER_B_PINSRC_LIST;
/* 初始化列表 {} 不能直接下标取用，先存成数组。1 = 不反向，-1 = 反向 */
static const s8            s_enc_sign [ENCODER_AXIS_MAX] = STEPPER_ENCODER_SIGN_LIST;

#if ENCODER_AB_SOFTWARE
/* --- 只有软件解码模式才用得到：A/B 各自的外部中断线 --- */
static const u8            s_a_eprt [ENCODER_AXIS_MAX] = ENCODER_A_EXTIPORT_LIST;
static const u8            s_b_eprt [ENCODER_AXIS_MAX] = ENCODER_B_EXTIPORT_LIST;
static const u32           s_a_line [ENCODER_AXIS_MAX] = ENCODER_A_EXTILINE_LIST;
static const u32           s_b_line [ENCODER_AXIS_MAX] = ENCODER_B_EXTILINE_LIST;
#endif

static GPIO_TypeDef *const s_z_port [ENCODER_AXIS_MAX] = ENCODER_Z_PORT_LIST;
static const u16           s_z_pin  [ENCODER_AXIS_MAX] = ENCODER_Z_PIN_LIST;
static const u8            s_z_src  [ENCODER_AXIS_MAX] = ENCODER_Z_PINSRC_LIST;
static const u8            s_z_eprt [ENCODER_AXIS_MAX] = ENCODER_Z_EXTIPORT_LIST;
static const u32           s_z_line [ENCODER_AXIS_MAX] = ENCODER_Z_EXTILINE_LIST;

static GPIO_TypeDef *const s_pwm_port[ENCODER_AXIS_MAX] = ENCPWM_PORT_LIST;
static const u16           s_pwm_pin [ENCODER_AXIS_MAX] = ENCPWM_PIN_LIST;
static const u8            s_pwm_src [ENCODER_AXIS_MAX] = ENCPWM_PINSRC_LIST;
static const u16           s_pwm_ch  [ENCODER_AXIS_MAX] = ENCPWM_CHANNEL_LIST;

/*====================== 小工具 ======================*/
static u8 Encoder_IsValidAxis(StepperAxis_t axis)
{
    return ((u32)axis < (u32)STEPPER_AXIS_COUNT) ? 1U : 0U;
}

/* 按端口打开对应的 GPIO 时钟 */
static void Encoder_GpioClockOn(GPIO_TypeDef *port)
{
    if (port == GPIOA)      { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); }
    else if (port == GPIOB) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); }
    else if (port == GPIOC) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); }
    else if (port == GPIOD) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE); }
    else if (port == GPIOE) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE); }
    else if (port == GPIOF) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE); }
    else if (port == GPIOG) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE); }
}

/* 读原始计数值 */
#if ENCODER_AB_SOFTWARE
/*
 * 软件解码：返回自己累加出来的计数。
 * 故意转成 u32 —— Encoder_GetCount() 里那套"无符号相减再转有符号"的
 * 回绕算法就能原样复用，回绕时不会算错。
 */
static u32 Encoder_ReadRaw(StepperAxis_t axis)
{
    return (u32)s_enc[axis].quad_count;
}
#else
/* 硬件解码：直接读定时器计数器 */
static u32 Encoder_ReadRaw(StepperAxis_t axis)
{
    return s_enc_tim[axis]->CNT;
}
#endif

/**
  * 判断"当前是正转还是反转"，用来决定 Z 越过时圈数加还是减。
  * 必须和 Encoder_GetCount() 的方向保持一致，否则圈数会越数越乱。
  * 返回 +1 或 -1。
  */
#if ENCODER_AB_SOFTWARE
static s32 Encoder_DirectionSign(StepperAxis_t axis)
{
    /* 软件解码：用最近一次 A/B 跳变算出来的方向 */
    s32 dir = (s32)s_enc[axis].last_dir;

    return (s_enc_sign[axis] < 0) ? -dir : dir;
}

/**
  * 读 A/B 两根线的当前电平，拼成 2 位状态：(A<<1) | B
  */
static u8 Encoder_ReadQuadState(StepperAxis_t axis)
{
    u8 a = (GPIO_ReadInputDataBit(s_enc_aport[axis], s_enc_apin[axis]) != 0U) ? 1U : 0U;
    u8 b = (GPIO_ReadInputDataBit(s_enc_bport[axis], s_enc_bpin[axis]) != 0U) ? 1U : 0U;

    return (u8)((a << 1) | b);
}

/*
 * 软件正交解码查找表。下标 = (上一次状态 << 2) | 这次状态，每个状态是 (A<<1)|B。
 * 值 = 这次跳变该加多少：
 *   +1 表示正转（A 超前 B 90 度）
 *   -1 表示反转
 *    0 表示电平没变，或者 A/B 同时跳了两个位（干扰或漏采），忽略不计
 *
 * 这张表和 STM32 定时器硬件编码器模式的行为完全一致（RM0090"编码器接口模式"），
 * 所以软件解码和硬件解码读出来的数、方向都一样。
 * 手推一遍：正转的电平顺序是 00 -> 10 -> 11 -> 01 -> 00（循环），
 * 对应的下标 2、11、13、4 全是 +1；反过来走就是 -1。
 * 如果实车发现正转时角度反而变小，不用改这张表，改 STEPPER_ENCODER_SIGN_LIST 即可。
 */
static const s8 s_quad[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
#else
static s32 Encoder_DirectionSign(StepperAxis_t axis)
{
    /* 编码器模式下 TIMx_CR1.DIR 由硬件维护：0 = 向上计数，1 = 向下计数 */
    u8 counting_down = ((s_enc_tim[axis]->CR1 & TIM_CR1_DIR) != 0U) ? 1U : 0U;
    u8 sign_inverted = (s_enc_sign[axis] < 0) ? 1U : 0U;

    if ((counting_down ^ sign_inverted) != 0U)
    {
        return -1;
    }

    return 1;
}
#endif

/*====================== 初始化：A/B 正交解码 ======================*/
void Encoder_Init(void)
{
    GPIO_InitTypeDef gpio;
    NVIC_InitTypeDef nvic;
    EXTI_InitTypeDef exti;
    u32 i;
#if !ENCODER_AB_SOFTWARE
    TIM_TimeBaseInitTypeDef time_base;
    TIM_ICInitTypeDef ic;
#endif

    /* 打开用到的 GPIO 时钟 */
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        Encoder_GpioClockOn(s_enc_aport[i]);
        Encoder_GpioClockOn(s_enc_bport[i]);
        Encoder_GpioClockOn(s_z_port[i]);
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

#if ENCODER_AB_SOFTWARE
    /*---------------- A/B 引脚：普通输入 + 外部中断（软件解码） ----------------*/
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;     /* 编码器是推挽输出，上拉只是保险 */

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        gpio.GPIO_Pin = s_enc_apin[i];
        GPIO_Init(s_enc_aport[i], &gpio);

        gpio.GPIO_Pin = s_enc_bpin[i];
        GPIO_Init(s_enc_bport[i], &gpio);

        /* 把 A、B 各自挂到自己的外部中断线上 */
        SYSCFG_EXTILineConfig(s_a_eprt[i], s_enc_asrc[i]);
        SYSCFG_EXTILineConfig(s_b_eprt[i], s_enc_bsrc[i]);

        /*
         * 先读一次当前电平当作"上一次状态"。
         * 不先读的话初值是 0，万一上电时 A/B 不是 00，
         * 第一次跳变查表会算出个错值，白丢一个计数。
         */
        s_enc[i].quad_state = Encoder_ReadQuadState((StepperAxis_t)i);
        s_enc[i].quad_count = 0;
        s_enc[i].last_dir   = 1;

        s_enc[i].zero_raw = 0U;
        s_enc[i].speed_last_count = 0;
        s_enc[i].z_count = 0;
        s_enc[i].count_at_z = 0;
    }

    /* A、B 都按上升沿 + 下降沿触发，这样才是 4 倍频 */
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        exti.EXTI_Line = (u32)(s_a_line[i] | s_b_line[i]);
        EXTI_Init(&exti);
    }
#else
    /*---------------- A/B 引脚 + 定时器编码器接口（硬件解码） ----------------*/
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        /* 开定时器时钟：TIM1/TIM8/TIM9~11 在 APB2，TIM2~TIM5 在 APB1 */
        if ((s_enc_tim[i] == TIM1) || (s_enc_tim[i] == TIM8) ||
            (s_enc_tim[i] == TIM9) || (s_enc_tim[i] == TIM10) ||
            (s_enc_tim[i] == TIM11))
        {
            if (s_enc_tim[i] == TIM1)       { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE); }
            else if (s_enc_tim[i] == TIM8)  { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE); }
            else if (s_enc_tim[i] == TIM9)  { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM9, ENABLE); }
            else if (s_enc_tim[i] == TIM10) { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM10, ENABLE); }
            else                            { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM11, ENABLE); }
        }
        else
        {
            if (s_enc_tim[i] == TIM2)       { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); }
            else if (s_enc_tim[i] == TIM3)  { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE); }
            else if (s_enc_tim[i] == TIM4)  { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); }
            else                            { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE); }
        }

        /* A、B 分别配成复用功能输入 */
        GPIO_PinAFConfig(s_enc_aport[i], s_enc_asrc[i], s_enc_af[i]);
        GPIO_PinAFConfig(s_enc_bport[i], s_enc_bsrc[i], s_enc_af[i]);

        gpio.GPIO_Mode  = GPIO_Mode_AF;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_Speed = GPIO_Speed_100MHz;
        gpio.GPIO_PuPd  = GPIO_PuPd_UP;     /* 编码器是推挽输出，上拉只是保险 */

        gpio.GPIO_Pin = s_enc_apin[i];
        GPIO_Init(s_enc_aport[i], &gpio);

        gpio.GPIO_Pin = s_enc_bpin[i];
        GPIO_Init(s_enc_bport[i], &gpio);

        /* 时基：不分频，计满就回绕。32 位的定时器计满才回绕，几乎不会溢出 */
        TIM_TimeBaseStructInit(&time_base);
        time_base.TIM_Prescaler     = 0U;
        time_base.TIM_Period        = (s_enc_bits[i] == 32U) ? 0xFFFFFFFFU : 0xFFFFU;
        time_base.TIM_CounterMode   = TIM_CounterMode_Up;
        time_base.TIM_ClockDivision = TIM_CKD_DIV1;
        TIM_TimeBaseInit(s_enc_tim[i], &time_base);

        /* 4 倍频：A、B 的上升沿和下降沿都计数 */
        TIM_EncoderInterfaceConfig(s_enc_tim[i], TIM_EncoderMode_TI12,
                                   TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

        /* 输入滤波器 10：编码器信号在电机旁边容易被干扰，滤一下更稳 */
        TIM_ICStructInit(&ic);
        ic.TIM_ICPolarity  = TIM_ICPolarity_Rising;
        ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
        ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
        ic.TIM_ICFilter    = 10;
        ic.TIM_Channel     = TIM_Channel_1;
        TIM_ICInit(s_enc_tim[i], &ic);
        ic.TIM_Channel     = TIM_Channel_2;
        TIM_ICInit(s_enc_tim[i], &ic);

        TIM_SetCounter(s_enc_tim[i], 0U);
        TIM_Cmd(s_enc_tim[i], ENABLE);

        s_enc[i].zero_raw = 0U;
        s_enc[i].speed_last_count = 0;
        s_enc[i].z_count = 0;
        s_enc[i].count_at_z = 0;
    }
#endif /* ENCODER_AB_SOFTWARE */

    /*---------------- Z 信号：上升沿外部中断 ----------------*/
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        gpio.GPIO_Mode  = GPIO_Mode_IN;
        gpio.GPIO_Speed = GPIO_Speed_100MHz;
        gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;   /* 没接信号时保持低电平，不会乱触发 */
        gpio.GPIO_Pin   = s_z_pin[i];
        GPIO_Init(s_z_port[i], &gpio);

        SYSCFG_EXTILineConfig(s_z_eprt[i], s_z_src[i]);
    }

    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;

    if (STEPPER_AXIS_COUNT > 1)
    {
        exti.EXTI_Line = (u32)(s_z_line[0] | s_z_line[1]);
    }
    else
    {
        exti.EXTI_Line = (u32)s_z_line[0];
    }

    EXTI_Init(&exti);

    nvic.NVIC_IRQChannel                   = ENCODER_Z_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

#if ENCODER_AB_SOFTWARE
    /*
     * A/B 外部中断。优先级给到最低的一档（抢占 3），原因是它触发得最频繁：
     * 1000 线编码器 4 倍频后每圈 4000 次，1000 转/分就有 6.7 万次/秒。
     * 它要是抢在 STEP 脉冲中断前面，脉冲时序就会被拖歪、电机失步，
     * 所以宁可让 A/B 计数偶尔晚一点，也要保证脉冲引擎优先。
     * 当前优先级：STEP 脉冲 = 1，Z 和 PWM 捕获 = 2，A/B = 3。
     */
    nvic.NVIC_IRQChannel                   = ENCODER_AB_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
#endif
}

/*====================== 位置 / 角度 / 速度 ======================*/
s32 Encoder_GetCount(StepperAxis_t axis)
{
    u32 raw;
    u32 zero;
    s32 delta;

    if (Encoder_IsValidAxis(axis) == 0U)
    {
        return 0;
    }

    raw  = Encoder_ReadRaw(axis);
    zero = s_enc[axis].zero_raw;

    /*
     * 用"无符号相减再转成有符号"求相对位移：
     *  - 32 位计数器直接转 s32，可以跨越 0xFFFFFFFF 回绕；
     *  - 16 位定时器先转 s16，超出 ±32767 才需要小心（约 ±8 圈，够用）。
     * 这样不管计数器从 0 回绕还是从最大值回绕都不会算错。
     *
     * 软件解码模式下 quad_count 本身就是 s32 累加出来的，
     * Encoder_ReadRaw() 已经转成 u32，走的就是下面 32 位这条路。
     */
#if ENCODER_AB_SOFTWARE
    delta = (s32)(raw - zero);
#else
    if (s_enc_bits[axis] == 32U)
    {
        delta = (s32)(raw - zero);
    }
    else
    {
        delta = (s32)(s16)((u16)raw - (u16)zero);
    }
#endif

    /* 方向反了就在配置里改 STEPPER_ENCODER_SIGN_LIST */
    if (s_enc_sign[axis] < 0)
    {
        return -delta;
    }

    return delta;
}

float Encoder_GetAngle(StepperAxis_t axis)
{
    /* 4000 个计数 = 360 度 */
    return ((float)Encoder_GetCount(axis) * 360.0f) /
           (float)STEPPER_ENCODER_COUNTS_PER_REV;
}

void Encoder_SetZero(StepperAxis_t axis)
{
    if (Encoder_IsValidAxis(axis) == 0U)
    {
        return;
    }

    s_enc[axis].zero_raw = Encoder_ReadRaw(axis);
    s_enc[axis].speed_last_count = 0;
    /* 零点变了，之前的圈数和 Z 记录也就没意义了，一起清零 */
    s_enc[axis].z_count = 0;
    s_enc[axis].count_at_z = 0;
}

void Encoder_SetZeroAll(void)
{
    u32 i;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        Encoder_SetZero((StepperAxis_t)i);
    }
}

float Encoder_GetSpeedDps(StepperAxis_t axis, u32 period_ms)
{
    s32 now;
    s32 delta;
    float speed;

    if ((Encoder_IsValidAxis(axis) == 0U) || (period_ms == 0U))
    {
        return 0.0f;
    }

    now   = Encoder_GetCount(axis);
    delta = now - s_enc[axis].speed_last_count;
    s_enc[axis].speed_last_count = now;

    /* 速度(度/秒) = 计数差 / 每圈计数 * 360度 / 时间(秒) */
    speed = ((float)delta / (float)STEPPER_ENCODER_COUNTS_PER_REV) * 360.0f *
            (1000.0f / (float)period_ms);
    return speed;
}

s32 Encoder_GetZCount(StepperAxis_t axis)
{
    if (Encoder_IsValidAxis(axis) == 0U)
    {
        return 0;
    }

    return s_enc[axis].z_count;
}

s32 Encoder_GetCountAtLastZ(StepperAxis_t axis)
{
    if (Encoder_IsValidAxis(axis) == 0U)
    {
        return 0;
    }

    return s_enc[axis].count_at_z;
}

#if ENCODER_AB_SOFTWARE
/**
  * A/B 外部中断处理（由 stm32f4xx_it.c 的 EXTI15_10_IRQHandler 调用）。
  *
  * 每来一个边沿就把新的 A/B 电平查一次表，累加到 quad_count 里。
  * 这就是软件版的"4 倍频正交解码"：
  *     A 上升、A 下降、B 上升、B 下降，一共 4 种边沿，每种都算一步。
  *
  * 【为什么不先判断"是哪条线触发的"】
  * 中断有响应延迟，等进到这里时可能 A、B 都已经变了。
  * 只按触发的那条线去推算，会漏掉中间那次跳变。
  * 所以统一"两条线一起读、查一次表"，无论如何都不会算错方向。
  *
  * 【中断里做的事要尽可能少】只有读引脚、查表、加法三件事。
  */
void Encoder_AB_IRQHandler(void)
{
    u32 pending = EXTI->PR;         /* 一次读完所有挂起标志，省得一条一条查 */
    u32 i;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        u32 lines = (u32)(s_a_line[i] | s_b_line[i]);
        u8  now;
        s8  step;

        if ((pending & lines) == 0U)
        {
            continue;
        }

        /*
         * 先清标志、再读电平。
         * 顺序反过来的话，清标志时会把"刚进来的那个边沿"一起清掉，
         * 那一步就丢了。先清后读，新来的边沿还能重新把标志置起来。
         */
        EXTI->PR = lines;

        now  = Encoder_ReadQuadState((StepperAxis_t)i);
        /* & 0x0F 是保险：万一定时器被打断导致状态变量损坏，也别越界读表 */
        step = s_quad[(u8)(((s_enc[i].quad_state << 2) | now) & 0x0FU)];

        s_enc[i].quad_state = now;

        if (step != 0)
        {
            s_enc[i].quad_count += (s32)step;
            s_enc[i].last_dir    = step;   /* 记下来给 Z 中断判方向用 */
        }
    }
}
#endif /* ENCODER_AB_SOFTWARE */

/**
  * Z 信号外部中断处理（由 stm32f4xx_it.c 的 EXTI9_5_IRQHandler 调用）。
  * Z 脉冲本身不带方向信息，所以进中断后要读 A/B 计数器的 DIR 位来判断
  * 这次是"正转越过"还是"反转越过"，据此把圈数加一或减一。
  * 注意：中断里只做计数和记位置，别放费时的代码。
  */
void Encoder_Z_IRQHandler(void)
{
    u32 i;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        if (EXTI_GetITStatus(s_z_line[i]) != RESET)
        {
            EXTI_ClearITPendingBit(s_z_line[i]);

            s_enc[i].z_count += Encoder_DirectionSign((StepperAxis_t)i);
            s_enc[i].count_at_z = Encoder_GetCount((StepperAxis_t)i);
        }
    }
}

/*====================== PWM 绝对角度 ======================*/
void EncoderPwm_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_ICInitTypeDef ic;
    NVIC_InitTypeDef nvic;
    u32 i;

    /* TIM10 挂在 APB2，和 TIM9 一样是 168MHz */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM10, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        Encoder_GpioClockOn(s_pwm_port[i]);
        GPIO_PinAFConfig(s_pwm_port[i], s_pwm_src[i], ENCPWM_AF);

        gpio.GPIO_Pin = s_pwm_pin[i];
        GPIO_Init(s_pwm_port[i], &gpio);

        s_pwm[i].rise      = 0U;
        s_pwm[i].high      = 0U;
        s_pwm[i].period    = 0U;
        s_pwm[i].seq       = 0U;
        s_pwm[i].last_seq  = 0U;
        s_pwm[i].have_rise = 0U;
    }

    /* 时基：168MHz / 168 = 1MHz，也就是 1us 一个计数。
       16 位计数器回绕周期 65.5ms，远大于 PWM 的 1ms 周期，不会绕晕 */
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler     = ENCPWM_PSC;
    time_base.TIM_Period        = 0xFFFFU;
    time_base.TIM_CounterMode   = TIM_CounterMode_Up;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(ENCPWM_TIM, &time_base);

    /* 两个通道各自直接映射到自己的引脚（不用交叉），先都按上升沿捕获 */
    TIM_ICStructInit(&ic);
    ic.TIM_ICPolarity  = TIM_ICPolarity_Rising;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter    = 0;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        ic.TIM_Channel = s_pwm_ch[i];
        TIM_ICInit(ENCPWM_TIM, &ic);
    }

    TIM_SetCounter(ENCPWM_TIM, 0U);

    /* 只给实际用到的通道开中断（单电机时 PB9 那一路完全不碰） */
    if (STEPPER_AXIS_COUNT > 1)
    {
        TIM_ITConfig(ENCPWM_TIM, TIM_IT_CC1 | TIM_IT_CC2, ENABLE);
    }
    else
    {
        TIM_ITConfig(ENCPWM_TIM, TIM_IT_CC1, ENABLE);
    }

    TIM_Cmd(ENCPWM_TIM, ENABLE);

    nvic.NVIC_IRQChannel                   = ENCPWM_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority        = 1U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

/**
  * 处理一个通道的一次捕获。
  * 思路：先抓上升沿 -> 记住时刻；再抓下降沿 -> 算出高电平宽度；
  * 下一次上升沿 -> 算出周期。如此往复，每次上升沿就得到一组完整的
  * "周期 + 高电平"，占空比 = high / period。
  */
static void EncoderPwm_HandleCapture(StepperAxis_t axis, u16 capture, u8 falling)
{
    if (falling == 0U)
    {
        /* 上升沿：与上一个上升沿的差值就是一个完整周期 */
        if (s_pwm[axis].have_rise != 0U)
        {
            s_pwm[axis].period = (u16)(capture - s_pwm[axis].rise);

            /*
             * 走到这里，high（上一周期的下降沿算出来的）和 period
             * 都来自同一个周期，凑齐一组，读的时候才不会高低电平对不上。
             */
            s_pwm[axis].seq++;
        }

        s_pwm[axis].rise = capture;
        s_pwm[axis].have_rise = 1U;
    }
    else
    {
        /* 下降沿：与最近一次上升沿的差值就是高电平宽度 */
        if (s_pwm[axis].have_rise != 0U)
        {
            s_pwm[axis].high = (u16)(capture - s_pwm[axis].rise);
        }
    }
}

/**
  * TIM10 捕获中断（由 stm32f4xx_it.c 的 TIM1_UP_TIM10_IRQHandler 调用）。
  * 每进一次中断就翻转该通道的捕获极性，这样同一个通道就能
  * 交替抓到上升沿和下降沿，省掉一个通道和从模式配置。
  *
  * 【注意】TIM10 是单通道定时器，根本没有 CCR2，
  * 所以下面轴2（通道2）那一整段在当前配置下是死代码，永远不会执行。
  * 留着是为了标明"轴2 的 PWM 读不了"这件事的根因：
  * 想读轴2 的 PWM，必须换一个至少有 2 个通道的定时器（见 stepper_config.h 第 5 节）。
  */
void EncoderPwm_IRQHandler(void)
{
    u32 status = ENCPWM_TIM->SR;

    /*---------- 轴1（通道1） ----------*/
    if ((status & TIM_SR_CC1IF) != 0U)
    {
        u16 capture = ENCPWM_TIM->CCR1;     /* 先读 CCR，读操作本身也会清标志 */
        /* 极性位要先读：它反映的是"刚抓到的这一跳"是上升沿还是下降沿，
           下面翻转之后就读不出来了 */
        u8  falling = ((ENCPWM_TIM->CCER & TIM_CCER_CC1P) != 0U) ? 1U : 0U;

        ENCPWM_TIM->SR = ~TIM_SR_CC1IF;

        EncoderPwm_HandleCapture(STEPPER_AXIS_1, capture, falling);

        /* 翻转捕获极性：这次抓上升沿，下次就抓下降沿。
           RM0090 里写了：通道使能时改 CCxP 可能产生一次假捕获，
           所以按"关通道 -> 改极性 -> 清标志 -> 开通道"的顺序来 */
        CLEAR_BIT(ENCPWM_TIM->CCER, TIM_CCER_CC1E);
        ENCPWM_TIM->CCER ^= TIM_CCER_CC1P;
        ENCPWM_TIM->SR = ~TIM_SR_CC1IF;
        SET_BIT(ENCPWM_TIM->CCER, TIM_CCER_CC1E);
    }

    /*---------- 轴2（通道2） ----------*/
    if ((status & TIM_SR_CC2IF) != 0U)
    {
        u16 capture = ENCPWM_TIM->CCR2;
        u8  falling = ((ENCPWM_TIM->CCER & TIM_CCER_CC2P) != 0U) ? 1U : 0U;

        ENCPWM_TIM->SR = ~TIM_SR_CC2IF;

        EncoderPwm_HandleCapture(STEPPER_AXIS_2, capture, falling);

        CLEAR_BIT(ENCPWM_TIM->CCER, TIM_CCER_CC2E);
        ENCPWM_TIM->CCER ^= TIM_CCER_CC2P;
        ENCPWM_TIM->SR = ~TIM_SR_CC2IF;
        SET_BIT(ENCPWM_TIM->CCER, TIM_CCER_CC2E);
    }
}

u8 EncoderPwm_GetAngle(StepperAxis_t axis, float *angle_deg)
{
    u32 primask;
    u32 seq;
    u16 high;
    u16 period;

    if ((Encoder_IsValidAxis(axis) == 0U) || (angle_deg == 0))
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    seq    = s_pwm[axis].seq;
    high   = s_pwm[axis].high;
    period = s_pwm[axis].period;

    /* 和上次读走的一样 = 没有新数据 = 信号断了或还没接 */
    if ((seq == 0U) || (seq == s_pwm[axis].last_seq))
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    s_pwm[axis].last_seq = seq;

    if (primask == 0U)
    {
        __enable_irq();
    }

    if (period == 0U)
    {
        return 0U;
    }

    *angle_deg = ((float)high * 360.0f) / (float)period;
    return 1U;
}
