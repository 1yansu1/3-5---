/**
  ******************************************************************************
  * @file    stepper.c
  * @brief   42 步进电机 STEP/DIR 脉冲输出的实现
  ******************************************************************************
  * 本文件移植自 WHEELTEC 云台工程中已验证的 bsp_d36a_stepper.c，
  * 由 HAL 库改写为标准外设库（StdPeriph）。原理说明见 stepper.h 文件头。
  *
  * 2026-10-31：电机换成 ZDT X42S 闭环一体机（两台），编码器在电机内部，
  * STEPPER_ENCODER_ENABLE=0，不再读外部 A/B；MoveAndCheck 的 lost_deg 固定写 0。
  ******************************************************************************
  */
#include "stepper.h"
#include "stepper_encoder.h"
#include "delay.h"      /* 闭环等待要用 delay_ms */
#include "tick.h"       /* 异步步进斜坡超时计时 */

/* 数组一律按最大轴数开，实际启用几个看 STEPPER_AXIS_COUNT */
#define STEPPER_AXIS_MAX            2U

/* 最小翻转间隔 10 个计数（=10us），防止频率太高中断来不及处理 */
#define STEPPER_MIN_TOGGLE_INTERVAL 10U

/* 连续旋转时每次续脉冲的时长（毫秒），小一点更跟手，大一点更省中断 */
#define STEPPER_RUN_CHUNK_MS        50U

/*
 * TIM1 是高级定时器，光配好通道还不够，必须置位 BDTR 的 MOE（主输出使能），
 * 否则 CCxE 打开了引脚上也不会有波形 —— 这是最容易踩的坑。
 */
#define STEPPER_SET_MOE()   SET_BIT(STEPPER_STEP_TIM->BDTR, TIM_BDTR_MOE)

/* 每个轴的运行状态。volatile 是因为这些变量会在中断里被改 */
typedef struct
{
    volatile u32 remaining_toggles; /* 剩余翻转次数（1 步 = 2 次翻转） */
    volatile u16 toggle_interval;   /* 相邻两次翻转的计数间隔（决定频率） */
    volatile u8  busy;              /* 1 = 正在发脉冲 */
    volatile u8  positive;          /* 逻辑转向：1 = 正转 */
    volatile s32 pulse_count;       /* 累计发出的脉冲数（带符号） */
    u8  level_positive;             /* DIR 引脚在"正转"时的电平 */
    u8  continuous;                 /* 1 = 连续旋转模式 */
    u32 run_freq_hz;                /* 连续旋转的频率 */
} StepperState_t;

static StepperState_t s_axis[STEPPER_AXIS_MAX];

/* 异步运动（同时跑两轴）的梯形斜坡状态，每个轴一份 */
typedef struct
{
    u8  active;         /* 1 = 正在按斜坡更新这个轴 */
    u32 steps;          /* 总脉冲数 */
    u32 start_freq;     /* 起步频率 */
    u32 target_freq;    /* 匀速频率 */
    u32 accel_pulses;   /* 加/减速段脉冲数 */
    u32 last_freq;      /* 上一次写进定时器的频率 */
    u32 start_tick;     /* 开始时刻 */
    u32 timeout_ms;     /* 超时保护 */
} StepperAsync_t;
static StepperAsync_t s_async[STEPPER_AXIS_MAX];

/* 引脚表：全部来自 stepper_config.h */
static GPIO_TypeDef *const s_step_port[STEPPER_AXIS_MAX] = STEPPER_STEP_PORT_LIST;
static const u16           s_step_pin [STEPPER_AXIS_MAX] = STEPPER_STEP_PIN_LIST;
static const u8            s_step_src [STEPPER_AXIS_MAX] = STEPPER_STEP_PINSRC_LIST;
static GPIO_TypeDef *const s_dir_port [STEPPER_AXIS_MAX] = STEPPER_DIR_PORT_LIST;
static const u16           s_dir_pin  [STEPPER_AXIS_MAX] = STEPPER_DIR_PIN_LIST;
static const u8            s_dir_pos_positive[STEPPER_AXIS_MAX] = STEPPER_DIR_POSITIVE_LIST;

/*
 * 进入/退出临界区：主循环和中断都会访问 s_axis，
 * 修改时必须先关总中断，防止改到一半被中断打断造成数据错乱。
 */
static u32 Stepper_EnterCritical(void)
{
    u32 primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void Stepper_ExitCritical(u32 primask)
{
    if (primask == 0U)
    {
        __enable_irq();     /* 只有进入前中断是开着的才重新打开 */
    }
}

static u8 Stepper_IsValidAxis(StepperAxis_t axis)
{
    return ((u32)axis < (u32)STEPPER_AXIS_COUNT) ? 1U : 0U;
}

/* 按端口打开对应的 GPIO 时钟。这样改了配置里的端口也能自动跟上 */
static void Stepper_GpioClockOn(GPIO_TypeDef *port)
{
    if (port == GPIOA)      { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); }
    else if (port == GPIOB) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); }
    else if (port == GPIOC) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); }
    else if (port == GPIOD) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE); }
    else if (port == GPIOE) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE); }
    else if (port == GPIOF) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE); }
    else if (port == GPIOG) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE); }
}

/* 逻辑转向 -> DIR 引脚实际电平 */
static u8 Stepper_LevelOf(StepperAxis_t axis, u8 positive)
{
    return (positive != 0U) ? s_dir_pos_positive[axis]
                            : (u8)(s_dir_pos_positive[axis] ^ 1U);
}

/*
 * 设置输出比较模式：
 *   TIM_OCMode_Toggle  -> 计数值追上 CCR 时引脚自动翻转（发脉冲用）
 *   TIM_OCMode_Inactive-> 强制输出低电平（停止时用，保证 STEP 停在低）
 */
static void Stepper_SetOutputMode(StepperAxis_t axis, u32 mode)
{
    if (axis == STEPPER_AXIS_1)
    {
        MODIFY_REG(STEPPER_STEP_TIM->CCMR1, TIM_CCMR1_OC1M, mode);
    }
    else
    {
        MODIFY_REG(STEPPER_STEP_TIM->CCMR1, TIM_CCMR1_OC2M, mode << 8U);
    }
}

/* 关闭该轴的比较中断并清中断标志 */
static void Stepper_DisableChannelInterrupt(StepperAxis_t axis)
{
    if (axis == STEPPER_AXIS_1)
    {
        CLEAR_BIT(STEPPER_STEP_TIM->DIER, TIM_DIER_CC1IE);
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC1IF;
    }
    else
    {
        CLEAR_BIT(STEPPER_STEP_TIM->DIER, TIM_DIER_CC2IE);
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC2IF;
    }
}

/* 停止一个轴（内部版本，调用前必须已经在临界区内） */
static void Stepper_StopUnsafe(StepperAxis_t axis)
{
    Stepper_DisableChannelInterrupt(axis);
    Stepper_SetOutputMode(axis, TIM_OCMode_Inactive);
    s_axis[axis].remaining_toggles = 0U;
    s_axis[axis].busy = 0U;
    s_axis[axis].continuous = 0U;
    s_axis[axis].run_freq_hz = 0U;
    s_async[axis].active = 0U;

    /* 用到的轴都停了才关定时器，省电而且计数器不再空转 */
    if ((s_axis[STEPPER_AXIS_1].busy == 0U) &&
        ((STEPPER_AXIS_COUNT == 1U) || (s_axis[STEPPER_AXIS_2].busy == 0U)))
    {
        CLEAR_BIT(STEPPER_STEP_TIM->CR1, TIM_CR1_CEN);
    }
}

/*
 * 把"脉冲频率"换算成"翻转间隔"（单位：定时器计数）。
 * 1 个脉冲 = 高电平 + 低电平 = 2 次翻转，
 * 所以翻转频率 = 2 * 脉冲频率，间隔 = 计数频率 / (2 * 脉冲频率)。
 * 加 denominator/2 是四舍五入，避免整数截断让频率偏低。
 *
 * 注意这里除的是 STEPPER_STEP_TICK_HZ（计数器实际计数频率 1MHz），
 * 不是 STEPPER_STEP_CLK_HZ（时钟频率 168MHz）！用错的话间隔会大 STEPPER_STEP_PSC_DIV 倍。
 */
static u8 Stepper_IntervalOf(u32 freq_hz, u16 *interval)
{
    u32 denominator;
    u32 tmp;

    if ((freq_hz < STEPPER_MIN_FREQ_HZ) || (freq_hz > STEPPER_MAX_FREQ_HZ))
    {
        return STEPPER_ERROR;
    }

    denominator = freq_hz * 2U;
    tmp = (STEPPER_STEP_TICK_HZ + (denominator / 2U)) / denominator;

    if ((tmp < STEPPER_MIN_TOGGLE_INTERVAL) || (tmp > 0xFFFFU))
    {
        return STEPPER_ERROR;
    }

    *interval = (u16)tmp;
    return STEPPER_OK;
}

void Stepper_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef time_base;
    NVIC_InitTypeDef nvic;
    u32 primask;
    u32 i;

    /*---------------- 1. 打开时钟 ----------------*/
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        Stepper_GpioClockOn(s_step_port[i]);
        Stepper_GpioClockOn(s_dir_port[i]);
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    /*---------------- 2. STEP 引脚：复用推挽输出 ----------------*/
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        GPIO_PinAFConfig(s_step_port[i], s_step_src[i], STEPPER_STEP_AF);
    }

    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    /* 一个轴一个轴地初始化，各轴的引脚可以分布在不同的端口上 */
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        gpio.GPIO_Pin = s_step_pin[i];
        GPIO_Init(s_step_port[i], &gpio);
    }

    /*---------------- 3. DIR 引脚：普通推挽输出 ----------------*/
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        gpio.GPIO_Pin = s_dir_pin[i];
        GPIO_Init(s_dir_port[i], &gpio);
    }

    /* 上电先把 DIR 拉低，等应用设了方向再说 */
    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        GPIO_ResetBits(s_dir_port[i], s_dir_pin[i]);
    }

    /*---------------- 4. TIM1 时基：168MHz / 168 = 1MHz ----------------*/
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler     = (u16)(STEPPER_STEP_PSC_DIV - 1U);
    time_base.TIM_Period        = 0xFFFFU;
    time_base.TIM_CounterMode   = TIM_CounterMode_Up;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(STEPPER_STEP_TIM, &time_base);

    /*---------------- 5. 状态复位 ----------------*/
    primask = Stepper_EnterCritical();

    CLEAR_BIT(STEPPER_STEP_TIM->CR1, TIM_CR1_CEN);
    CLEAR_BIT(STEPPER_STEP_TIM->DIER, TIM_DIER_CC1IE | TIM_DIER_CC2IE);

    for (i = 0U; i < STEPPER_AXIS_MAX; i++)
    {
        s_axis[i].remaining_toggles = 0U;
        s_axis[i].toggle_interval   = 0U;
        s_axis[i].busy              = 0U;
        s_axis[i].positive          = STEPPER_DIR_POS;
        s_axis[i].pulse_count       = 0;
        s_axis[i].continuous        = 0U;
        s_axis[i].run_freq_hz       = 0U;
        s_axis[i].level_positive    = s_dir_pos_positive[i];
    }

    /* 两路输出强制低电平（STEP 空闲时必须是低电平） */
    Stepper_SetOutputMode(STEPPER_AXIS_1, TIM_OCMode_Inactive);
    Stepper_SetOutputMode(STEPPER_AXIS_2, TIM_OCMode_Inactive);

    /* 使能比较输出。只使能实际用到的轴，用不到的通道不碰。
       TIM1 是高级定时器，还必须置位主输出使能 MOE，
       否则引脚上永远没有波形——这是最容易踩的坑 */
    if (STEPPER_AXIS_COUNT > 1)
    {
        SET_BIT(STEPPER_STEP_TIM->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E);
    }
    else
    {
        SET_BIT(STEPPER_STEP_TIM->CCER, TIM_CCER_CC1E);
    }

    STEPPER_SET_MOE();

    STEPPER_STEP_TIM->SR = 0U;  /* 清除所有中断标志 */

    Stepper_ExitCritical(primask);

    /*---------------- 6. 中断 ----------------*/
    /* 优先级设高一点，保证脉冲节拍准 */
    nvic.NVIC_IRQChannel                   = STEPPER_STEP_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0U;   /* STEP 脉冲最高优先级，避免被别的中断拖出长间隙 */
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /*---------------- 7. 编码器初始化（X42S 不接外部编码器） ----------------*/
#if STEPPER_ENCODER_ENABLE
    Encoder_Init();
    EncoderPwm_Init();
#endif
}

u8 Stepper_SetDir(StepperAxis_t axis, u8 positive)
{
    u32 primask;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    if ((positive != STEPPER_DIR_POS) && (positive != STEPPER_DIR_NEG))
    {
        return STEPPER_ERROR;
    }

    primask = Stepper_EnterCritical();

    /* 运行中不允许换向：脉冲发到一半换向会造成丢步 */
    if (s_axis[axis].busy != 0U)
    {
        Stepper_ExitCritical(primask);
        return STEPPER_BUSY;
    }

    s_axis[axis].positive = positive;

    if (Stepper_LevelOf(axis, positive) != 0U)
    {
        GPIO_SetBits(s_dir_port[axis], s_dir_pin[axis]);
    }
    else
    {
        GPIO_ResetBits(s_dir_port[axis], s_dir_pin[axis]);
    }

    Stepper_ExitCritical(primask);
    return STEPPER_OK;
}

u8 Stepper_GetDir(StepperAxis_t axis)
{
    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_DIR_POS;
    }

    return s_axis[axis].positive;
}

u8 Stepper_Move(StepperAxis_t axis, u32 steps, u32 freq_hz)
{
    u16 interval;
    u32 primask;
    u8  ret;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    if (steps == 0U)
    {
        Stepper_Stop(axis);
        return STEPPER_OK;
    }

    /* 翻转次数不能溢出 */
    if (steps > (0xFFFFFFFFu / 2U))
    {
        return STEPPER_ERROR;
    }

    ret = Stepper_IntervalOf(freq_hz, &interval);
    if (ret != STEPPER_OK)
    {
        return ret;
    }

    primask = Stepper_EnterCritical();

    if (s_axis[axis].busy != 0U)
    {
        Stepper_ExitCritical(primask);
        return STEPPER_BUSY;        /* 上一段脉冲还没发完 */
    }

    Stepper_DisableChannelInterrupt(axis);
    Stepper_SetOutputMode(axis, TIM_OCMode_Inactive);

    s_axis[axis].toggle_interval = interval;
    s_axis[axis].remaining_toggles = steps * 2U;
    s_axis[axis].busy = 1U;

    /*
     * 把 CCR 设到"当前计数值 + 一个间隔"处，然后切到翻转模式并开中断。
     * 计数值追上 CCR 时输出第一次翻转（STEP 变高），中断里继续往后推。
     */
    if (axis == STEPPER_AXIS_1)
    {
        STEPPER_STEP_TIM->CCR1 = (u16)(STEPPER_STEP_TIM->CNT + interval);
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC1IF;
        Stepper_SetOutputMode(axis, TIM_OCMode_Toggle);
        SET_BIT(STEPPER_STEP_TIM->CCER, TIM_CCER_CC1E);
        SET_BIT(STEPPER_STEP_TIM->DIER, TIM_DIER_CC1IE);
    }
    else
    {
        STEPPER_STEP_TIM->CCR2 = (u16)(STEPPER_STEP_TIM->CNT + interval);
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC2IF;
        Stepper_SetOutputMode(axis, TIM_OCMode_Toggle);
        SET_BIT(STEPPER_STEP_TIM->CCER, TIM_CCER_CC2E);
        SET_BIT(STEPPER_STEP_TIM->DIER, TIM_DIER_CC2IE);
    }

    STEPPER_SET_MOE();
    SET_BIT(STEPPER_STEP_TIM->CR1, TIM_CR1_CEN);    /* 启动定时器 */

    Stepper_ExitCritical(primask);
    return STEPPER_OK;
}

u8 Stepper_MoveDir(StepperAxis_t axis, u8 positive, u32 steps, u32 freq_hz)
{
    u8 ret = Stepper_SetDir(axis, positive);

    if (ret != STEPPER_OK)
    {
        return ret;
    }

    return Stepper_Move(axis, steps, freq_hz);
}

u8 Stepper_Feed(StepperAxis_t axis, u32 steps, u32 freq_hz)
{
    u16 interval;
    u32 primask;
    u8  ret;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    if (steps == 0U)
    {
        return STEPPER_OK;
    }

    if (steps > (0xFFFFFFFFu / 4U))
    {
        return STEPPER_ERROR;
    }

    ret = Stepper_IntervalOf(freq_hz, &interval);
    if (ret != STEPPER_OK)
    {
        return ret;
    }

    primask = Stepper_EnterCritical();

    if (s_axis[axis].busy != 0U)
    {
        /*
         * 该轴还在发脉冲：直接把翻转次数加上去（每步 2 次，加偶数次
         * 保证脉冲串结束时 STEP 仍停在低电平），新频率从下一次翻转生效。
         * 这样新旧两段脉冲之间没有任何间隙。
         */
        s_axis[axis].remaining_toggles += steps * 2U;
        s_axis[axis].toggle_interval = interval;
        Stepper_ExitCritical(primask);
        return STEPPER_OK;
    }

    Stepper_ExitCritical(primask);

    /* 该轴已停：按普通方式启动一段新脉冲 */
    return Stepper_Move(axis, steps, freq_hz);
}

u8 Stepper_Run(StepperAxis_t axis, u8 positive, u32 freq_hz)
{
    u16 interval;
    u8  ret;
    u32 chunk;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    ret = Stepper_IntervalOf(freq_hz, &interval);
    if (ret != STEPPER_OK)
    {
        return ret;
    }

    ret = Stepper_SetDir(axis, positive);
    if (ret != STEPPER_OK)
    {
        return ret;
    }

    /* 一次发 chunk 个脉冲，主循环里由 Stepper_Loop 负责续杯 */
    chunk = (freq_hz * STEPPER_RUN_CHUNK_MS) / 1000U;
    if (chunk == 0U)
    {
        chunk = 1U;
    }

    ret = Stepper_Move(axis, chunk, freq_hz);
    if (ret != STEPPER_OK)
    {
        return ret;
    }

    s_axis[axis].run_freq_hz  = freq_hz;
    s_axis[axis].continuous   = 1U;
    return STEPPER_OK;
}

void Stepper_Stop(StepperAxis_t axis)
{
    u32 primask;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return;
    }

    primask = Stepper_EnterCritical();
    Stepper_StopUnsafe(axis);
    Stepper_ExitCritical(primask);
}

void Stepper_StopAll(void)
{
    u32 primask = Stepper_EnterCritical();

    Stepper_StopUnsafe(STEPPER_AXIS_1);
    if (STEPPER_AXIS_COUNT > 1)
    {
        Stepper_StopUnsafe(STEPPER_AXIS_2);
    }

    Stepper_ExitCritical(primask);
}

u8 Stepper_IsBusy(StepperAxis_t axis)
{
    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return 0U;
    }

    return s_axis[axis].busy;
}

u32 Stepper_GetRemaining(StepperAxis_t axis)
{
    u32 toggles;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return 0U;
    }

    toggles = s_axis[axis].remaining_toggles;
    return (toggles + 1U) / 2U;
}

s32 Stepper_GetPulseCount(StepperAxis_t axis)
{
    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return 0;
    }

    return s_axis[axis].pulse_count;
}

void Stepper_ResetPulseCount(StepperAxis_t axis)
{
    u32 primask;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return;
    }

    primask = Stepper_EnterCritical();
    s_axis[axis].pulse_count = 0;
    Stepper_ExitCritical(primask);
}

/**
  * 主循环里调用：连续旋转模式下负责给脉冲串"续杯"。
  * 不用连续旋转功能的话，这个函数不调也没关系。
  */
void Stepper_Loop(void)
{
    u32 i;
    u32 chunk;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        if (s_axis[i].continuous == 0U)
        {
            continue;
        }

        chunk = (s_axis[i].run_freq_hz * STEPPER_RUN_CHUNK_MS) / 1000U;
        if (chunk == 0U)
        {
            chunk = 1U;
        }

        /* 剩余不足一次续杯的量就补上，保证永远发不完（直到 Stop） */
        if (Stepper_GetRemaining((StepperAxis_t)i) < chunk)
        {
            Stepper_Feed((StepperAxis_t)i, chunk, s_axis[i].run_freq_hz);
        }
    }
}

/**
  * TIM1 比较中断：每次引脚翻转后进入这里。
  * 工作：翻转次数减一 -> 没发完就把 CCR 往后推一个间隔 -> 发完就停该轴。
  * 本函数由 stm32f4xx_it.c 中的 TIM1_CC_IRQHandler() 调用。
  */
void Stepper_IRQHandler(void)
{
    u32 status = STEPPER_STEP_TIM->SR;
    u32 interrupt_enable = STEPPER_STEP_TIM->DIER;
    s32 step_dir;

    /* ---------- 轴1（通道1） ---------- */
    if (((status & TIM_SR_CC1IF) != 0U) &&
        ((interrupt_enable & TIM_DIER_CC1IE) != 0U))
    {
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC1IF;   /* 清中断标志 */

        if (s_axis[STEPPER_AXIS_1].remaining_toggles > 0U)
        {
            s_axis[STEPPER_AXIS_1].remaining_toggles--;

            /* 翻转后剩奇数个 = 刚才那次是上升沿 = 完成了一个完整脉冲 */
            if ((s_axis[STEPPER_AXIS_1].remaining_toggles & 1U) != 0U)
            {
                step_dir = (s_axis[STEPPER_AXIS_1].positive != 0U) ? 1 : -1;
                s_axis[STEPPER_AXIS_1].pulse_count += step_dir;
            }
        }

        if (s_axis[STEPPER_AXIS_1].remaining_toggles == 0U)
        {
            Stepper_StopUnsafe(STEPPER_AXIS_1);     /* 发完了，自动停 */
        }
        else
        {
            /* 把下一次翻转点往后推一个间隔（16 位自然回绕，无需特殊处理） */
            STEPPER_STEP_TIM->CCR1 = (u16)(STEPPER_STEP_TIM->CNT +
                                     s_axis[STEPPER_AXIS_1].toggle_interval);
        }
    }

    /* ---------- 轴2（通道2） ---------- */
    if (((status & TIM_SR_CC2IF) != 0U) &&
        ((interrupt_enable & TIM_DIER_CC2IE) != 0U))
    {
        STEPPER_STEP_TIM->SR = ~TIM_SR_CC2IF;

        if (s_axis[STEPPER_AXIS_2].remaining_toggles > 0U)
        {
            s_axis[STEPPER_AXIS_2].remaining_toggles--;

            if ((s_axis[STEPPER_AXIS_2].remaining_toggles & 1U) != 0U)
            {
                step_dir = (s_axis[STEPPER_AXIS_2].positive != 0U) ? 1 : -1;
                s_axis[STEPPER_AXIS_2].pulse_count += step_dir;
            }
        }

        if (s_axis[STEPPER_AXIS_2].remaining_toggles == 0U)
        {
            Stepper_StopUnsafe(STEPPER_AXIS_2);
        }
        else
        {
            STEPPER_STEP_TIM->CCR2 = (u16)(STEPPER_STEP_TIM->CNT +
                                     s_axis[STEPPER_AXIS_2].toggle_interval);
        }
    }

    /* 用到的轴都空闲时关掉定时器 */
    if ((s_axis[STEPPER_AXIS_1].busy == 0U) &&
        ((STEPPER_AXIS_COUNT == 1U) || (s_axis[STEPPER_AXIS_2].busy == 0U)))
    {
        CLEAR_BIT(STEPPER_STEP_TIM->CR1, TIM_CR1_CEN);
    }
}

/*==============================================================================
 *                          闭环 与 自检
 *==============================================================================
 * 上面全部是"开环"部分：只管把脉冲发出去，不知道电机到底转到哪了。
 * 下面这一层把编码器（stepper_encoder.h）用起来，封装成两个最常用的功能：
 *
 *      Stepper_MoveToAngle()  转到指定的绝对角度
 *      Stepper_MoveAndCheck() 走一段并核对真实角度（查丢步）
 *
 * 都做成"调一次就转到位"的形式，main 里一行就能用，不用自己写 while 等忙闲。
 *
 * 【为什么闭环不是多余的】步进电机开环转一圈，理论上是 3200 个脉冲，
 * 但转速太快、负载太重、驱动器电流太小都会丢步，实际可能只转了 358 度。
 * 有了编码器就能发现这件事，并且按误差补发脉冲纠正回来。
 *
 * 【重要】这几个函数是阻塞的：调用后会卡在函数里直到电机停稳。
 * 阻塞期间不响应按键。要做"边走边响应"的场合请用开环的 Stepper_Move()。
 *
 * 【换算关系，别搞混】
 *     编码器：每圈 4000 个计数（STEPPER_ENCODER_COUNTS_PER_REV）
 *     电机  ：每圈 3200 个脉冲（STEP_PULSES_PER_REV = 200 * 细分 16）
 * 两者不是 1:1，所以"误差多少个计数"必须换算成"要补发多少个脉冲"，
 * 直接把计数当脉冲发会转多 25%。
 *============================================================================*/

s32 Stepper_DegToCounts(float deg)
{
    float counts = (deg * (float)STEPPER_ENCODER_COUNTS_PER_REV) / 360.0f;

    /* 四舍五入到最近的整数计数（deg 为负时也要正确取整） */
    if (counts >= 0.0f)
    {
        return (s32)(counts + 0.5f);
    }

    return (s32)(counts - 0.5f);
}

float Stepper_CountsToDeg(s32 counts)
{
    return ((float)counts * 360.0f) / (float)STEPPER_ENCODER_COUNTS_PER_REV;
}

/**
  * 算"发 steps 个脉冲、频率 freq_hz"要花多少毫秒，留出余量后当超时时间用。
  *
  *      超时(ms) = steps * 1000 / freq_hz * CL_TIMEOUT_FACTOR + CL_TIMEOUT_MARGIN_MS
  *
  * 用浮点算是因为 steps 可能上万，steps*1000 整数乘法会溢出 32 位。
  *
  * 【为什么必须跟着 steps 走】这个值原来写死成 3000ms，而转一圈 3200 个脉冲
  * 在 1000Hz 下要 3.2 秒，于是每次都在还差 200 个脉冲时被判超时强停，
  * 少转 22.5 度。超时时间必须由"这一轮的运动量"决定，不能定死。
  */
static u32 Stepper_TimeoutOf(u32 steps, u32 freq_hz)
{
    float need_ms;

    /* 频率非法就按最慢频率算：宁可多等一会，也不要误判成超时把电机截停 */
    if ((freq_hz < STEPPER_MIN_FREQ_HZ) || (freq_hz > STEPPER_MAX_FREQ_HZ))
    {
        freq_hz = STEPPER_MIN_FREQ_HZ;
    }

    need_ms = ((float)steps * 1000.0f) / (float)freq_hz;

    return (u32)(need_ms * (float)CL_TIMEOUT_FACTOR) + CL_TIMEOUT_MARGIN_MS;
}

u8 Stepper_WaitDone(StepperAxis_t axis, u32 timeout_ms)
{
    u32 waited = 0U;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    /*
     * 每 1ms 查一次忙闲标志，直到这一段脉冲发完。
     * 加超时是为了防止电机堵转、编码器或驱动器异常时程序永远卡死：
     * 等够了就强制停车并返回错误码，让上层能闪灯报警。
     */
    while (Stepper_IsBusy(axis) != 0U)
    {
        if ((timeout_ms != 0U) && (waited >= timeout_ms))
        {
            Stepper_Stop(axis);
            return STEPPER_ERROR;
        }

        delay_ms(1);
        waited++;
    }

    return STEPPER_OK;
}

u8 Stepper_MoveToAngle(StepperAxis_t axis, float target_deg, u32 freq_hz)
{
#if STEPPER_ENCODER_ENABLE
    s32 target;
    s32 error;
    s32 abs_error;
    s32 count_before;   /* 本轮补发前的编码器计数，用来判断编码器有没有反应 */
    u32 steps;
    u32 round;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    /* 目标角度先换算成编码器计数，后面全程用整数计数比较，不用反复做浮点 */
    target = Stepper_DegToCounts(target_deg);

    for (round = 0U; round < CL_MAX_ROUNDS; round++)
    {
        /*
         * 误差 = 目标 - 当前。
         * 正数说明还差着，要正转；负数说明转过头了，要反转。
         */
        error = target - Encoder_GetCount(axis);

        /* 误差已经落在容差内，说明到位了 */
        if ((error <= CL_TOLERANCE_COUNTS) && (error >= -CL_TOLERANCE_COUNTS))
        {
            return STEPPER_OK;
        }

        /*
         * 误差计数 -> 需要补发的脉冲数：
         *     脉冲数 = |误差计数| / 每圈计数 * 每圈脉冲数
         * 加 0.5 是四舍五入，避免整数截断导致每一轮都少转一点点。
         */
        abs_error = (error > 0) ? error : -error;
        steps = (u32)(((float)abs_error * (float)STEP_PULSES_PER_REV) /
                      (float)STEPPER_ENCODER_COUNTS_PER_REV + 0.5f);

        /* 哪怕只差一点点也要发一步，否则永远进不了容差 */
        if (steps == 0U)
        {
            steps = 1U;
        }

        /* 单轮补发量封顶：编码器没接时误差恒定，不封顶会算出天文数字 */
        if (steps > CL_MAX_STEPS_PER_ROUND)
        {
            steps = CL_MAX_STEPS_PER_ROUND;
        }

        /* 记下补发前的位置，用来验证这一轮电机到底动没动 */
        count_before = Encoder_GetCount(axis);

        /* 朝误差减小的方向发脉冲 */
        if (Stepper_MoveDir(axis, (error > 0) ? STEPPER_DIR_POS : STEPPER_DIR_NEG,
                            steps, freq_hz) != STEPPER_OK)
        {
            return STEPPER_ERROR;
        }

        /*
         * 等这一段发完（超时按本轮脉冲数和频率算，见 Stepper_TimeoutOf），
         * 再歇一小会等电机停稳，然后重新测量进入下一轮。
         */
        if (Stepper_WaitDone(axis, Stepper_TimeoutOf(steps, freq_hz)) != STEPPER_OK)
        {
            return STEPPER_ERROR;
        }

        delay_ms(CL_PERIOD_MS);

        /*
         * 刚发出去 steps 个脉冲，编码器读数却一点没变 —— 说明编码器没接、
         * 线松了、A/B 接反了，或者电机被堵住根本没动。这几种情况再补下去，
         * 每一轮都会以为"还差得远"，电机就一直转个不停（只靠下面的轮数
         * 上限兜底太晚了，实测要转到几十秒才停）。所以这里直接放弃，
         * 让上层闪灯报警。
         */
        if (Encoder_GetCount(axis) == count_before)
        {
            return STEPPER_ERROR;
        }
    }

    /* 调够 CL_MAX_ROUNDS 轮还是没进容差：一般是堵转、负载太重或编码器有问题 */
    return STEPPER_ERROR;
#else
    /* X42S 的编码器在电机内部，STM32 没有 A/B 可读，这个闭环接口用不了。
       要做相对转动请用 Stepper_TurnRevs()，它走开环脉冲 + 内部闭环电机。 */
    (void)axis;
    (void)target_deg;
    (void)freq_hz;
    return STEPPER_ERROR;
#endif
}

/**
  * 相对转动指定角度（阻塞）。
  *
  * 【为什么不用闭环】这个函数原来是把目标角度丢给 Stepper_MoveToAngle
  * 做闭环的，结果一旦编码器没接 / 线松了 / 读数不变，闭环就一轮轮地
  * 认为"还差得远"，不停补发脉冲，电机停不下来（要转几十秒才被轮数上限拦住）。
  *
  * 转多少度是个明确的动作，不该因为一个外接编码器出问题就失控。
  * 所以改成开环：角度换算成脉冲数，发完就停，一个脉冲都不多发。
  *
  * 【代价与补救】开环本身不知道电机有没有丢步，所以留了 lost_deg 出参：
  * 传一个 float 的地址进去，函数转完会读一次编码器核对，把
  * "实际角度 - 理论角度"写进去；传 NULL 就跳过核对。
  * 编码器没接时核对值会正好差一整圈数（转 5 圈报 -1800 度），一眼能看出来。
  *
  * deg      : 要转过的角度（度）。正数正转，负数反转，0 表示原地不动。
  * freq_hz  : 转速（Hz，10 ~ 20000）。
  * lost_deg : 出参，可以传 NULL。含义见上。
  *
  * 返回 STEPPER_OK 表示脉冲发完了；STEPPER_ERROR 表示参数错，
  * 或者被超时截停（卡住、堵转）。
  */
u8 Stepper_TurnAngle(StepperAxis_t axis, float deg, u32 freq_hz, float *lost_deg)
{
    float abs_deg;
    float dummy;        /* lost_deg 传 NULL 时，用它接住核对结果 */
    u32   steps;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    /* 先给出参一个确定值，后面任何一条出错路径返回，调用方都不会读到脏数据 */
    if (lost_deg != 0)
    {
        *lost_deg = 0.0f;
    }

    if (deg == 0.0f)
    {
        return STEPPER_OK;
    }

    /* 角度 -> 脉冲数：角度 / 360 * 每圈脉冲数，加 0.5 是四舍五入 */
    abs_deg = (deg > 0.0f) ? deg : -deg;
    steps = (u32)((abs_deg * (float)STEP_PULSES_PER_REV) / 360.0f + 0.5f);

    /* 角度小到不足一个脉冲也要发一步，否则调用方以为转了其实没动 */
    if (steps == 0U)
    {
        steps = 1U;
    }

    return Stepper_MoveAndCheck(axis,
                                (deg > 0.0f) ? STEPPER_DIR_POS : STEPPER_DIR_NEG,
                                steps, freq_hz,
                                (lost_deg != 0) ? lost_deg : &dummy);
}

/**
  * 相对转动指定圈数（阻塞）。
  *
  * 圈数换算成角度以后，和 Stepper_TurnAngle 是同一件事，不用重复写。
  *
  * revs     : 要转的圈数。正数正转，负数反转，可以带小数，0.5f 是半圈。
  * freq_hz  : 转速（Hz，10 ~ 20000）。
  * lost_deg : 出参，可以传 NULL，含义同 Stepper_TurnAngle。
  *
  * 【一次别转太多圈】编码器是 16 位定时器，核对时最多可靠读到约 ±32767
  * 个计数（每圈 4000 计数），也就是大约 ±8 圈。超过这个范围时转动本身
  * 还是准的（开环嘛），但 lost_deg 会失真，不能再信。要转更多请分几次调。
  */
u8 Stepper_TurnRevs(StepperAxis_t axis, float revs, u32 freq_hz, float *lost_deg)
{
    return Stepper_TurnAngle(axis, revs * 360.0f, freq_hz, lost_deg);
}

/* 启动一次带梯形加减速的非阻塞运动：立即返回，脉冲在中断里发；
   频率曲线由 Stepper_AsyncTask() 在主循环里按已走脉冲数更新。
   两轴可以各自调用一次，同时运动。 */
u8 Stepper_TurnRevsAsync(StepperAxis_t axis, float revs, u32 freq_hz)
{
    float abs_revs;
    u32   steps;
    u32   start_freq;
    u32   target_freq;
    u32   accel_pulses;
    u8    positive;
    u8    ret;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }
    if (revs == 0.0f)
    {
        return STEPPER_OK;
    }

    abs_revs = (revs > 0.0f) ? revs : -revs;
    steps = (u32)(abs_revs * (float)STEP_PULSES_PER_REV + 0.5f);
    if (steps == 0U)
    {
        steps = 1U;
    }
    positive = (revs > 0.0f) ? STEPPER_DIR_POS : STEPPER_DIR_NEG;

    target_freq = freq_hz;
    if (target_freq > STEPPER_MAX_FREQ_HZ)
    {
        target_freq = STEPPER_MAX_FREQ_HZ;
    }
    start_freq = STEPPER_START_FREQ_HZ;
    if (axis == STEPPER_AXIS_1)
    {
        if (start_freq > STEPPER_START_FREQ_AXIS1_HZ)
        {
            start_freq = STEPPER_START_FREQ_AXIS1_HZ;
        }
    }
    if (start_freq > target_freq)
    {
        start_freq = target_freq;
    }
    if (start_freq < STEPPER_MIN_FREQ_HZ)
    {
        start_freq = STEPPER_MIN_FREQ_HZ;
    }

    accel_pulses = steps / 3U;
    if (axis == STEPPER_AXIS_1)
    {
        u32 ramp_max = STEP_PULSES_PER_REV * STEPPER_AXIS1_RAMP_MAX_REVS;
        if (accel_pulses > ramp_max)
        {
            accel_pulses = ramp_max;
        }
    }
    else if (accel_pulses > STEP_PULSES_PER_REV)
    {
        accel_pulses = STEP_PULSES_PER_REV;
    }
    if (accel_pulses < STEPPER_RAMP_MIN_PULSES)
    {
        start_freq = target_freq;
        accel_pulses = 0U;
    }

    ret = Stepper_MoveDir(axis, positive, steps, start_freq);
    if (ret != STEPPER_OK)
    {
        return STEPPER_ERROR;
    }

    s_async[axis].steps        = steps;
    s_async[axis].start_freq   = start_freq;
    s_async[axis].target_freq  = target_freq;
    s_async[axis].accel_pulses = accel_pulses;
    s_async[axis].last_freq    = start_freq;
    s_async[axis].start_tick   = Tick_Get();
    s_async[axis].timeout_ms   = Stepper_TimeoutOf(steps, (start_freq + target_freq) / 2U);
    s_async[axis].active       = 1U;
    return STEPPER_OK;
}

/* 主循环调用：更新异步运动的加减速频率，处理超时。 */
void Stepper_AsyncTask(void)
{
    u32 i;
    u32 left;
    u32 done;
    u32 freq;

    for (i = 0U; i < (u32)STEPPER_AXIS_COUNT; i++)
    {
        if (s_async[i].active == 0U)
        {
            continue;
        }
        if (Stepper_IsBusy((StepperAxis_t)i) == 0U)
        {
            s_async[i].active = 0U;
            continue;
        }
        if (Tick_Elapsed(s_async[i].start_tick) >= s_async[i].timeout_ms)
        {
            Stepper_Stop((StepperAxis_t)i);
            s_async[i].active = 0U;
            continue;
        }

        left = Stepper_GetRemaining((StepperAxis_t)i);
        if (left > s_async[i].steps)
        {
            left = s_async[i].steps;
        }
        done = s_async[i].steps - left;

        if ((s_async[i].accel_pulses != 0U) && (done < s_async[i].accel_pulses))
        {
            freq = s_async[i].start_freq +
                   (u32)(((float)(s_async[i].target_freq - s_async[i].start_freq) * (float)done) /
                         (float)s_async[i].accel_pulses);
        }
        else if ((s_async[i].accel_pulses != 0U) && (left < s_async[i].accel_pulses))
        {
            freq = s_async[i].start_freq +
                   (u32)(((float)(s_async[i].target_freq - s_async[i].start_freq) * (float)left) /
                         (float)s_async[i].accel_pulses);
        }
        else
        {
            freq = s_async[i].target_freq;
        }

        if (freq != s_async[i].last_freq)
        {
            if (Stepper_ChangeFreq((StepperAxis_t)i, freq) == STEPPER_OK)
            {
                s_async[i].last_freq = freq;
            }
            else if (Stepper_IsBusy((StepperAxis_t)i) == 0U)
            {
                s_async[i].active = 0U;
            }
        }
    }
}

/**
  * 只改频率、不加脉冲 —— 给正在走的那一段换速度（加减速用）。
  *
  * 【和 Stepper_Feed 的区别】Stepper_Feed 是"再追加一段脉冲，顺便换频率"，
  * 会改变总行程；这个函数只动速度，行程一个脉冲都不多不少。
  *
  * 【为什么不会停顿】中断里是 "CCR += toggle_interval"，间隔一改，
  * 下一次翻转就用新值，脉冲串从头到尾是连续的，听不出换挡。
  *
  * 【返回失败的一种正常情况】如果调用时这一段刚好发完了（busy 已经是 0），
  * 就没有"下一次翻转"可改，会返回 STEPPER_ERROR。加减速循环里要把这种
  * 情况当成"已经跑完了"，不能当成故障。
  */
u8 Stepper_ChangeFreq(StepperAxis_t axis, u32 freq_hz)
{
    u16 interval;
    u32 primask;

    if (Stepper_IsValidAxis(axis) == 0U)
    {
        return STEPPER_ERROR;
    }

    if (Stepper_IntervalOf(freq_hz, &interval) != STEPPER_OK)
    {
        return STEPPER_ERROR;
    }

    primask = Stepper_EnterCritical();

    if (s_axis[axis].busy == 0U)
    {
        Stepper_ExitCritical(primask);
        return STEPPER_ERROR;
    }

    s_axis[axis].toggle_interval = interval;

    Stepper_ExitCritical(primask);
    return STEPPER_OK;
}

/**
  * 带梯形加减速的定长运动（阻塞）。
  *
  * 频率曲线（横轴是走过的脉冲数）：
  *
  *            _______________________
  *           /                       \
  *      ____/                         \____
  *    起步                            停止
  *    |加速|        匀速          |减速|
  *
  * 【为什么必须要加减速】步进电机静止时能直接跟上的频率（启动频率）只有
  * 1~3kHz，超过就会因为转子跟不上旋转磁场而原地抖着嗡嗡响、一步都不走。
  * 想跑到 12kHz 以上就只能慢慢升上去。减速同样不能省：高速下突然切断脉冲，
  * 转子会带着惯性冲过头，白丢几步。
  *
  * 【怎么变速的】主循环每隔 STEPPER_RAMP_TICK_MS 毫秒算一次当前该用的频率，
  * 通过 Stepper_ChangeFreq 改定时器翻转间隔。全程只有一段脉冲串，
  * 中间没有停顿和间隙。
  */
static u8 Stepper_RunRamped(StepperAxis_t axis, u8 positive, u32 steps,
                            u32 start_freq_hz, u32 target_freq_hz)
{
    u32 accel_pulses;
    u32 done;
    u32 left;
    u32 freq;
    u32 last_freq;
    u32 timeout_ms;
    u32 waited = 0U;

    /* 目标频率超过软件上限就削到上限，免得 IntervalOf 直接判非法 */
    if (target_freq_hz > STEPPER_MAX_FREQ_HZ)
    {
        target_freq_hz = STEPPER_MAX_FREQ_HZ;
    }

    /* 1 号轴（机械臂上下）用更低的起步频率，起步冲击小一点，避免把车架带抖 */
    if (axis == STEPPER_AXIS_1)
    {
        if (start_freq_hz > STEPPER_START_FREQ_AXIS1_HZ)
        {
            start_freq_hz = STEPPER_START_FREQ_AXIS1_HZ;
        }
    }

    /* 目标比起步还低（或调用方传了很低的频率）-> 根本不需要加速 */
    if (start_freq_hz > target_freq_hz)
    {
        start_freq_hz = target_freq_hz;
    }

    /* 起步频率太低的话定时器装不下那个间隔，抬到下限 */
    if (start_freq_hz < STEPPER_MIN_FREQ_HZ)
    {
        start_freq_hz = STEPPER_MIN_FREQ_HZ;
    }

    /*
     * 加速段和减速段最多各占三分之一行程，再按"最多一圈"封顶。
     *
     * 斜坡长度是按加速度算出来的，跟总行程没关系：从 1500Hz 升到 12000Hz
     * 在 42 步进上大约要 0.5 秒 / 3000 多个脉冲，差不多正好一圈。
     * 长行程如果老老实实按三分之一去铺，光加速减速就要好几秒，纯属浪费。
     */
    accel_pulses = steps / 3U;
    if (axis == STEPPER_AXIS_1)
    {
        u32 ramp_max = STEP_PULSES_PER_REV * STEPPER_AXIS1_RAMP_MAX_REVS;
        if (accel_pulses > ramp_max)
        {
            accel_pulses = ramp_max;
        }
    }
    else if (accel_pulses > STEP_PULSES_PER_REV)
    {
        accel_pulses = STEP_PULSES_PER_REV;
    }

    /*
     * 行程太短就铺不开斜坡（还没升到目标频率就该开始降了），退回恒定频率。
     * 注意 freq_hz <= STEPPER_START_FREQ_HZ 时也走这条路：起步频率本来就
     * 等于目标频率，加减速自然退化成"没有加减速"，和以前的行为一模一样。
     */
    if (accel_pulses < STEPPER_RAMP_MIN_PULSES)
    {
        start_freq_hz = target_freq_hz;
        accel_pulses  = 0U;
    }

    if (Stepper_MoveDir(axis, positive, steps, start_freq_hz) != STEPPER_OK)
    {
        return STEPPER_ERROR;
    }

    /*
     * 超时按"起步频率和目标频率的中间值"估。
     *
     * 【为什么不用起步频率】那样估出来的时间太长了：1500Hz 起步、12000Hz 匀速、
     * 48000 个脉冲，按起步频率算要 32 秒，再乘 2 倍余量就是 65 秒。
     * 真堵转时用户得盯着电机干等一分钟才看到报警。
     * 取中间值（6750Hz）估出 15 秒，仍然远大于实际需要的 4.4 秒，误判不了。
     */
    timeout_ms = Stepper_TimeoutOf(steps,
                                   (start_freq_hz + target_freq_hz) / 2U);
    last_freq  = start_freq_hz;

    while (Stepper_IsBusy(axis) != 0U)
    {
        left = Stepper_GetRemaining(axis);
        done = steps - left;

        if ((accel_pulses != 0U) && (done < accel_pulses))
        {
            /* 加速段：已经走了多少脉冲，决定现在该跑到多快 */
            freq = start_freq_hz +
                   (u32)(((float)(target_freq_hz - start_freq_hz) * (float)done) /
                         (float)accel_pulses);
        }
        else if ((accel_pulses != 0U) && (left < accel_pulses))
        {
            /* 减速段：还剩多少脉冲，决定还该跑多快（剩 0 就回到起步频率） */
            freq = start_freq_hz +
                   (u32)(((float)(target_freq_hz - start_freq_hz) * (float)left) /
                         (float)accel_pulses);
        }
        else
        {
            freq = target_freq_hz;      /* 匀速段 */
        }

        if (freq != last_freq)
        {
            /*
             * 这里失败只有一种可能：上面刚判断完还在忙，中断就把最后几个
             * 脉冲发完停车了，于是 ChangeFreq 找不到"正在走的那一段"。
             * 那是正常跑完，不是故障，跳出循环按成功返回。
             */
            if (Stepper_ChangeFreq(axis, freq) != STEPPER_OK)
            {
                break;
            }
            last_freq = freq;
        }

        delay_ms(STEPPER_RAMP_TICK_MS);
        waited += STEPPER_RAMP_TICK_MS;

        if (waited >= timeout_ms)
        {
            Stepper_Stop(axis);
            return STEPPER_ERROR;
        }
    }

    return STEPPER_OK;
}

/**
  * 开环走一段，再用编码器核对真实转过的角度（阻塞）。
  *
  * 【返回值】成功返回 STEPPER_OK，偏差写进 *lost_deg，单位度：
  *      接近 0      -> 没丢步
  *      负得比较多  -> 少转了（丢步，通常转速太快或驱动器电流太小）
  *      正得比较多  -> 多转了（一般是指令频率被抬高了，或有机械回程差）
  *
  * 【为什么失败不返回 0.0f】以前这个函数的返回值就是偏差本身，出错时返回 0.0f。
  * 结果"超时被截停"和"一个脉冲都没丢"在调用方看来一模一样，是个会骗人的接口：
  * 电机少转了 22.5 度，返回值却是 0，丢步报警一次都不闪。
  * 所以现在改成 u8 返回码 + 指针出参，失败绝不伪装成"没问题"。
  */
u8 Stepper_MoveAndCheck(StepperAxis_t axis, u8 positive,
                        u32 steps, u32 freq_hz, float *lost_deg)
{
#if STEPPER_ENCODER_ENABLE
    s32   count_start;
    s32   count_expect;
    s32   count_actual;
    float expect_deg;
#endif

    if ((Stepper_IsValidAxis(axis) == 0U) || (steps == 0U))
    {
        return STEPPER_ERROR;
    }

#if STEPPER_ENCODER_ENABLE
    if (lost_deg == 0)
    {
        return STEPPER_ERROR;
    }

    /* 记住起步瞬间的编码器计数，结束时跟它相减就是实际转过多少 */
    count_start = Encoder_GetCount(axis);
#endif

    /*
     * 开环发脉冲，阻塞到发完。
     *
     * 【为什么用带加减速的版本】以前这里是 "Stepper_MoveDir + Stepper_WaitDone"，
     * 也就是拿目标频率直接就发，一步到位。转速一超过电机的启动频率，转子就
     * 跟不上，只会原地嗡嗡响不转——频率设得越高反而越不动。
     * Stepper_RunRamped 会从 STEPPER_START_FREQ_HZ 起步，走完再降回来，
     * 所以高频也能转得起来。超时判断已经在里面了，不用再调 Stepper_WaitDone。
     *
     * 频率不高于起步频率时，斜坡自动退化成恒定频率，行为和以前完全一致。
     */
    if (Stepper_RunRamped(axis, positive, steps,
                          STEPPER_START_FREQ_HZ, freq_hz) != STEPPER_OK)
    {
        return STEPPER_ERROR;
    }

#if STEPPER_ENCODER_ENABLE
    /*
     * 理论值：这么多脉冲"应该"转过多少度。
     *     角度 = 脉冲数 / 每圈脉冲数 * 360
     * 再换算成编码器计数（反转要取负），好跟编码器读数直接比。
     */
    expect_deg   = ((float)steps * 360.0f) / (float)STEP_PULSES_PER_REV;
    count_expect = Stepper_DegToCounts(expect_deg);

    if (positive == STEPPER_DIR_NEG)
    {
        count_expect = -count_expect;
    }

    count_actual = Encoder_GetCount(axis) - count_start;

    /* 偏差换算成角度：正 = 多转了，负 = 少转了（丢步） */
    *lost_deg = Stepper_CountsToDeg(count_actual - count_expect);
#else
    /* X42S 没有外部编码器：脉冲发完就算完成，没有测量依据，
       lost_deg 固定写 0；调用方不能拿它判断是否丢步。 */
    if (lost_deg != 0)
    {
        *lost_deg = 0.0f;
    }
#endif

    return STEPPER_OK;
}
