#include "wheel_encoder.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 四个 JGB37-520 轮子编码器（读圈数 / 读距离 / 读转速）
//
//引脚、解码方式、为什么只能"两个硬件 + 两个软件"、四个坑、怎么校准，
//全写在 wheel_encoder.h 的文件头，这里不重复。
//
//本文件的软件正交解码部分（s_quad[] 表 + EXTI->PR 一次读完 + 先清标志再读电平）
//是照着 HARDWARE/STEPPER/stepper_encoder.c 抄的，两边口径保持一致，
//改哪边都记得看另一边。
//////////////////////////////////////////////////////////////////////////////////

/* 编码器个数。四个轮子四个编码器，和 pwm.h 的 MotorId_t 一一对应 */
#define WHEEL_ENC_NUM       4U

/* 编译期检查：编码器个数必须和 pwm.h 里 MotorId_t 的路数一致。
   对不上说明 pwm.h 的枚举改了，本文件下面这张表要跟着改。
   这行是"故意写错就编不过"的写法，不占任何空间。 */
typedef char WheelEnc_CountCheck[(WHEEL_ENC_NUM == (u32)MOTOR_COUNT) ? 1 : -1];

/*====================== 引脚 / 解码方式表（内容全来自 wheel_encoder.h） ======================*/
typedef struct
{
    u8            hardware;     /* 1 = 定时器硬件正交解码，0 = 软件 EXTI 解码 */
    TIM_TypeDef  *tim;          /* hardware=1 时用得到 */
    u8            af;           /* hardware=1 时用得到 */
    GPIO_TypeDef *a_port;
    u16           a_pin;
    u8            a_src;
    GPIO_TypeDef *b_port;
    u16           b_pin;
    u8            b_src;
    u32           a_line;       /* hardware=0 时用得到 */
    u32           b_line;       /* hardware=0 时用得到 */
} WheelEncPin_t;

/* 顺序必须和 pwm.h 的 MotorId_t 一致：
   [0] 左上 [1] 左下 [2] 右下 [3] 右上 */
static const WheelEncPin_t s_pin[WHEEL_ENC_NUM] =
{
    /* E1 左上（驱动板 A 路）PC6 / PC7 —— TIM8 硬件 */
    {
        ENCODER_1_HARDWARE, ENCODER_1_TIM, ENCODER_1_AF,
        ENCODER_1_A_PORT, ENCODER_1_A_PIN, ENCODER_1_A_SRC,
        ENCODER_1_B_PORT, ENCODER_1_B_PIN, ENCODER_1_B_SRC,
        ENCODER_1_A_EXTILINE, ENCODER_1_B_EXTILINE
    },
    /* E2 左下（驱动板 B 路）PA15 / PB3 —— 软件 EXTI */
    {
        ENCODER_2_HARDWARE, ENCODER_2_TIM, ENCODER_2_AF,
        ENCODER_2_A_PORT, ENCODER_2_A_PIN, ENCODER_2_A_SRC,
        ENCODER_2_B_PORT, ENCODER_2_B_PIN, ENCODER_2_B_SRC,
        ENCODER_2_A_EXTILINE, ENCODER_2_B_EXTILINE
    },
    /* E3 右下（驱动板 C 路）PA6 / PA7 —— TIM3 硬件 */
    {
        ENCODER_3_HARDWARE, ENCODER_3_TIM, ENCODER_3_AF,
        ENCODER_3_A_PORT, ENCODER_3_A_PIN, ENCODER_3_A_SRC,
        ENCODER_3_B_PORT, ENCODER_3_B_PIN, ENCODER_3_B_SRC,
        ENCODER_3_A_EXTILINE, ENCODER_3_B_EXTILINE
    },
    /* E4 右上（驱动板 D 路）PB6 / PB7 —— 软件 EXTI */
    {
        ENCODER_4_HARDWARE, ENCODER_4_TIM, ENCODER_4_AF,
        ENCODER_4_A_PORT, ENCODER_4_A_PIN, ENCODER_4_A_SRC,
        ENCODER_4_B_PORT, ENCODER_4_B_PIN, ENCODER_4_B_SRC,
        ENCODER_4_A_EXTILINE, ENCODER_4_B_EXTILINE
    }
};

/* 方向表：1 = 不反，-1 = 反。哪一路反了改 wheel_encoder.h 的 ENCODER_SIGN_LIST */
static const s8 s_sign[WHEEL_ENC_NUM] = ENCODER_SIGN_LIST;

/*====================== 运行时状态 ======================*/
typedef struct
{
    volatile s32 raw;       /* 32 位原始计数。软件解码在中断里加，硬件解码在这里拉长 */
    volatile u8  state;     /* 软件解码：上一次读到的 A/B 电平，(A<<1)|B */
    u16          last_cnt;  /* 硬件解码：上次读到的 16 位 CNT，用来算增量 */
    s32          zero;      /* 清零那一刻的 raw */
    s32          speed_last_count;  /* 上次测速时的计数 */
} WheelEncState_t;

static WheelEncState_t s_state[WHEEL_ENC_NUM];

/*====================== 小工具 ======================*/

/* 按端口打开对应的 GPIO 时钟 */
static void WheelEnc_GpioClockOn(GPIO_TypeDef *port)
{
	if (port == GPIOA)      { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); }
	else if (port == GPIOB) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); }
	else if (port == GPIOC) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); }
	else if (port == GPIOD) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE); }
	else if (port == GPIOE) { RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE); }
}

/* 按端口给出 SYSCFG 要用的"外部中断端口号"。
   SYSCFG_EXTILineConfig() 要两个参数：哪个端口、哪个脚号。
   脚号就是 PinSource，端口号必须用 EXTI_PortSourceGPIOx 这套常量，
   而 GPIOx 指针本身不能直接喂进去，所以这里手工映射一下。 */
static u8 WheelEnc_PortToExtiSrc(GPIO_TypeDef *port)
{
	if (port == GPIOA)      { return EXTI_PortSourceGPIOA; }
	else if (port == GPIOB) { return EXTI_PortSourceGPIOB; }
	else if (port == GPIOC) { return EXTI_PortSourceGPIOC; }
	else if (port == GPIOD) { return EXTI_PortSourceGPIOD; }
	else if (port == GPIOE) { return EXTI_PortSourceGPIOE; }

	return EXTI_PortSourceGPIOA;    /* 到不了这里；真到了说明表填错了 */
}

/* 按定时器开时钟：TIM1/TIM8/TIM9~TIM11 在 APB2，TIM2~TIM5、TIM12~TIM14 在 APB1 */
static void WheelEnc_TimClockOn(TIM_TypeDef *tim)
{
	if (tim == TIM1)      { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE); }
	else if (tim == TIM8) { RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE); }
	else if (tim == TIM2) { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); }
	else if (tim == TIM3) { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE); }
	else if (tim == TIM4) { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); }
	else if (tim == TIM5) { RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE); }
}

/* 读 A/B 两根线的当前电平，拼成 2 位状态：(A<<1) | B */
static u8 WheelEnc_QuadState(u8 i)
{
	u8 a = (GPIO_ReadInputDataBit(s_pin[i].a_port, s_pin[i].a_pin) != 0U) ? 1U : 0U;
	u8 b = (GPIO_ReadInputDataBit(s_pin[i].b_port, s_pin[i].b_pin) != 0U) ? 1U : 0U;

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
 * 所以本文件里"硬件解码"和"软件解码"读出来的数、方向都一样。
 * 手推一遍：正转的电平顺序是 00 -> 10 -> 11 -> 01 -> 00（循环），
 * 对应的下标 2、11、13、4 全是 +1；反过来走就是 -1。
 * 如果实车发现正转时圈数反而变小，不用改这张表，改 ENCODER_SIGN_LIST 即可。
 */
static const s8 s_quad[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

/*
 * 读原始计数（32 位，未减零点、未按方向取反）。
 *
 * 软件解码那两路：中断里已经在往 s_state[i].raw 上加了，这里直接拿来用。
 *
 * 硬件解码那两路：定时器只有 16 位，跑 24 圈（32767 个计数）就回绕一次，
 * 所以这里每次读都把"和上次的差值"累加进一个 32 位变量，跑多远都不会绕。
 * 【代价】两次调用之间不能转过 32767 个计数（约 24 圈），否则中间那次
 * 回绕就丢了。闭环控制里 Motion_Task() 每毫秒都会调一次，远远够；
 * 但要是有谁写了个 delay_ms(5000) 然后才来读一次，那就可能丢数。
 */
static s32 WheelEnc_RawCount(u8 i)
{
	if (s_pin[i].hardware != 0U)
	{
		u16 now   = (u16)(s_pin[i].tim->CNT);
		s16 delta = (s16)(u16)(now - s_state[i].last_cnt);

		s_state[i].last_cnt = now;
		s_state[i].raw     += (s32)delta;
	}

	return s_state[i].raw;
}

/* 硬件正交解码那两路的定时器初始化 */
static void WheelEnc_HwInit(u8 i)
{
	TIM_TimeBaseInitTypeDef time_base;
	TIM_ICInitTypeDef ic;
	TIM_TypeDef *tim = s_pin[i].tim;

	/* 时基：不分频，计满就回绕。16 位计数器，回绕由 WheelEnc_RawCount() 负责接上 */
	TIM_TimeBaseStructInit(&time_base);
	time_base.TIM_Prescaler     = 0U;
	time_base.TIM_Period        = 0xFFFFU;
	time_base.TIM_CounterMode   = TIM_CounterMode_Up;
	time_base.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(tim, &time_base);

	/* 4 倍频：A、B 的上升沿和下降沿都计数 */
	TIM_EncoderInterfaceConfig(tim, TIM_EncoderMode_TI12,
	                           TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

	/* 输入滤波器 10：编码器信号在电机旁边容易被干扰，滤一下更稳 */
	TIM_ICStructInit(&ic);
	ic.TIM_ICPolarity  = TIM_ICPolarity_Rising;
	ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
	ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
	ic.TIM_ICFilter    = 10;
	ic.TIM_Channel     = TIM_Channel_1;
	TIM_ICInit(tim, &ic);
	ic.TIM_Channel     = TIM_Channel_2;
	TIM_ICInit(tim, &ic);

	TIM_SetCounter(tim, 0U);
	TIM_Cmd(tim, ENABLE);
}

/*====================== 初始化 ======================*/
void WheelEncoder_Init(void)
{
	GPIO_InitTypeDef gpio;
	EXTI_InitTypeDef exti;
	NVIC_InitTypeDef nvic;
	u8 i;

	/*---------- 时钟 ----------*/
	for (i = 0U; i < WHEEL_ENC_NUM; i++)
	{
		WheelEnc_GpioClockOn(s_pin[i].a_port);
		WheelEnc_GpioClockOn(s_pin[i].b_port);
		if (s_pin[i].hardware != 0U)
		{
			WheelEnc_TimClockOn(s_pin[i].tim);
		}
	}

	/* EXTI 要靠 SYSCFG 决定"这条中断线挂到哪个端口上"，时钟必须开 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

	/*---------- 一路一路配 ----------*/
	for (i = 0U; i < WHEEL_ENC_NUM; i++)
	{
		s_state[i].raw              = 0;
		s_state[i].zero             = 0;
		s_state[i].speed_last_count = 0;
		s_state[i].last_cnt         = 0;
		s_state[i].state            = 0;

		if (s_pin[i].hardware != 0U)
		{
			/*---- 硬件正交解码：A/B 配成定时器的复用输入 ----*/
			GPIO_PinAFConfig(s_pin[i].a_port, s_pin[i].a_src, s_pin[i].af);
			GPIO_PinAFConfig(s_pin[i].b_port, s_pin[i].b_src, s_pin[i].af);

			gpio.GPIO_Mode  = GPIO_Mode_AF;
			gpio.GPIO_OType = GPIO_OType_PP;
			gpio.GPIO_Speed = GPIO_Speed_100MHz;
			gpio.GPIO_PuPd  = GPIO_PuPd_UP;     /* 编码器是推挽输出，上拉只是保险 */

			gpio.GPIO_Pin = s_pin[i].a_pin;
			GPIO_Init(s_pin[i].a_port, &gpio);
			gpio.GPIO_Pin = s_pin[i].b_pin;
			GPIO_Init(s_pin[i].b_port, &gpio);

			WheelEnc_HwInit(i);
		}
		else
		{
			/*---- 软件 EXTI 解码：A/B 配成普通输入 + 双边沿中断 ----*/
			gpio.GPIO_Mode  = GPIO_Mode_IN;
			gpio.GPIO_Speed = GPIO_Speed_100MHz;
			/* 上拉不只是"保险"：PA15 是板载 Flash 的片选，上拉保证没接编码器
			   的时候片选是高、Flash 不被选中，不会跟着时钟乱动 */
			gpio.GPIO_PuPd  = GPIO_PuPd_UP;

			gpio.GPIO_Pin = s_pin[i].a_pin;
			GPIO_Init(s_pin[i].a_port, &gpio);
			gpio.GPIO_Pin = s_pin[i].b_pin;
			GPIO_Init(s_pin[i].b_port, &gpio);

			/* 把 A、B 各自挂到自己的外部中断线上 */
			SYSCFG_EXTILineConfig(WheelEnc_PortToExtiSrc(s_pin[i].a_port), s_pin[i].a_src);
			SYSCFG_EXTILineConfig(WheelEnc_PortToExtiSrc(s_pin[i].b_port), s_pin[i].b_src);

			/*
			 * 先读一次当前电平当作"上一次状态"。
			 * 不先读的话初值是 0，万一上电时 A/B 不是 00，
			 * 第一次跳变查表会算出个错值，白丢一个计数。
			 */
			s_state[i].state = WheelEnc_QuadState(i);

			/* A、B 都按上升沿 + 下降沿触发，这样才是 4 倍频 */
			exti.EXTI_Mode    = EXTI_Mode_Interrupt;
			exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
			exti.EXTI_LineCmd = ENABLE;
			exti.EXTI_Line    = (u32)(s_pin[i].a_line | s_pin[i].b_line);
			EXTI_Init(&exti);
		}
	}

	/*---------- 三个中断向量 ----------*/
	/*
	 * EXTI15_10：E2 的 A 相 PA15（同一个向量里还有步进编码器的 PB10/PB11）
	 * EXTI9_5  ：E4 的 A/B 相 PB6/PB7（同一个向量里还有步进编码器的 Z 相 PD5）
	 * EXTI3    ：E2 的 B 相 PB3（这个向量只有我们用）
	 *
	 * 三个都给【抢占 2、子 0】，比 IMU 的 (3,1) 高一级：
	 * IMU 一次连读校验要 2~3ms，这期间编码器边沿必须先服务，
	 * 否则一次读就会丢掉好几个计数，轮速环看到的是假速度。
	 * 编码器能打断软件 I2C 没关系——I2C 只是时钟被拉长，
	 * LSM6DSR 不会超时；真正要防的是 STEP 脉冲（抢占 1），
	 * 它仍然能抢在编码器前面，脉冲时序不会被拖歪。
	 * 编码器中断只有读引脚、查表、加法几条指令，晚几微秒不影响别的。
	 */
	nvic.NVIC_IRQChannelPreemptionPriority = 2U;
	nvic.NVIC_IRQChannelSubPriority        = 0U;
	nvic.NVIC_IRQChannelCmd                = ENABLE;

	nvic.NVIC_IRQChannel = EXTI15_10_IRQn;
	NVIC_Init(&nvic);
	nvic.NVIC_IRQChannel = EXTI9_5_IRQn;
	NVIC_Init(&nvic);
	nvic.NVIC_IRQChannel = EXTI3_IRQn;
	NVIC_Init(&nvic);
}

/*====================== 读数 ======================*/
s32 WheelEncoder_GetCount(MotorId_t id)
{
	u8  i;
	s32 raw;
	s32 d;

	if ((u32)id >= (u32)WHEEL_ENC_NUM)
	{
		return 0;
	}

	i   = (u8)id;
	raw = WheelEnc_RawCount(i);

	/*
	 * 用"无符号相减再转有符号"求相对位移：
	 * raw 是 32 位累加值，跨 0xFFFFFFFF 回绕时这样算也不会错。
	 */
	d = (s32)((u32)raw - (u32)s_state[i].zero);

	/* 方向反了就在 wheel_encoder.h 的 ENCODER_SIGN_LIST 里改 */
	if (s_sign[i] < 0)
	{
		return -d;
	}

	return d;
}

float WheelEncoder_GetRevs(MotorId_t id)
{
	/* 每圈 ENCODER_COUNTS_PER_REV 个计数（默认 1320） */
	return (float)WheelEncoder_GetCount(id) / ENCODER_COUNTS_PER_REV;
}

float WheelEncoder_GetDistanceMM(MotorId_t id)
{
	return WheelEncoder_GetRevs(id) * WHEEL_CIRCUM_MM;
}

float WheelEncoder_GetSpeedRPM(MotorId_t id, u32 period_ms)
{
	s32   now;
	s32   delta;

	if (((u32)id >= (u32)WHEEL_ENC_NUM) || (period_ms == 0U))
	{
		return 0.0f;
	}

	now   = WheelEncoder_GetCount(id);
	delta = now - s_state[id].speed_last_count;
	s_state[id].speed_last_count = now;

	/* 转速(转/分) = 计数差 / 每圈计数 x (60000ms / 两次间隔ms) */
	return ((float)delta / ENCODER_COUNTS_PER_REV) * (60000.0f / (float)period_ms);
}

void WheelEncoder_ResetCount(MotorId_t id)
{
	s32 raw;

	if ((u32)id >= (u32)WHEEL_ENC_NUM)
	{
		return;
	}

	raw = WheelEnc_RawCount((u8)id);    /* 先把硬件那 16 位拉长到最新，再记零点 */

	s_state[id].zero = raw;
	/* 零点变了，上次的测速基准也就没意义了，一起清掉 */
	s_state[id].speed_last_count = 0;
}

void WheelEncoder_ResetAll(void)
{
	u8 i;

	for (i = 0U; i < WHEEL_ENC_NUM; i++)
	{
		WheelEncoder_ResetCount((MotorId_t)i);
	}
}

/*====================== 外部中断（软件解码那两路） ======================*/
/**
  * 编码器 A/B 外部中断处理。
  * 由 stm32f4xx_it.c 的 EXTI15_10_IRQHandler / EXTI9_5_IRQHandler /
  * EXTI3_IRQHandler 三个地方转发进来，三个都是调这一个函数。
  *
  * 每来一个边沿就把新的 A/B 电平查一次表，累加到 raw 里。
  * 这就是软件版的"4 倍频正交解码"：
  *     A 上升、A 下降、B 上升、B 下降，一共 4 种边沿，每种都算一步。
  *
  * 【为什么不先判断"是哪条线触发的"】
  * 中断有响应延迟，等进到这里时可能 A、B 都已经变了。
  * 只按触发的那条线去推算，会漏掉中间那次跳变。
  * 所以统一"两条线一起读、查一次表"，无论如何都不会算错方向。
  *
  * 【为什么从三个向量都调它不会重复计数】
  * 这个函数一进来就把 EXTI->PR 整个读一遍，只处理自己那四条线
  * （3/6/7/15），处理完就把对应位清掉。同一个边沿不可能被算两次。
  * 硬件解码的 E1、E3 走的是定时器复用输入，根本不产生 EXTI 事件。
  *
  * 【中断里做的事要尽可能少】只有读引脚、查表、加法三件事。
  */
void WheelEncoder_ExtiIRQHandler(void)
{
	u32 pending = EXTI->PR;     /* 一次读完所有挂起标志，省得一条一条查 */
	u8  i;

	for (i = 0U; i < WHEEL_ENC_NUM; i++)
	{
		u32 lines;
		u8  now;
		s8  step;

		if (s_pin[i].hardware != 0U)
		{
			continue;           /* 硬件解码那两路不归这里管 */
		}

		lines = (u32)(s_pin[i].a_line | s_pin[i].b_line);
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

		now  = WheelEnc_QuadState(i);
		/* & 0x0F 是保险：万一定时器被打断导致状态变量损坏，也别越界读表 */
		step = s_quad[(u8)(((s_state[i].state << 2) | now) & 0x0FU)];

		s_state[i].state = now;

		if (step != 0)
		{
			s_state[i].raw += (s32)step;
		}
	}
}
