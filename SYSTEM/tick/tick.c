#include "tick.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 1ms 系统心跳（TIM7 中断）
//
//为什么要有这个东西、为什么要用 TIM7、为什么比较时间必须用 Tick_Elapsed()，
//全写在 tick.h 的文件头，这里不重复。
//
//TIM7 挂在 APB1 上：PCLK1 = 42MHz，APB1 分频系数不为 1 时定时器时钟要 x2，
//所以 TIM7CLK = 84MHz。
//     84MHz / 84   = 1MHz      一个计数 = 1us
//     1MHz / 1000  = 1kHz      1000 个计数 = 1ms 进一次中断
//////////////////////////////////////////////////////////////////////////////////

/* 从上电（Tick_Init）到现在一共过了多少毫秒。
   【为什么不用 volatile】主循环只读、中断只写，32 位读写都是单条指令，
   不存在"读到一半被中断改掉"的问题，所以不需要 volatile 去防编译器优化。
   加 volatile 反而会让 Tick_Get() 每次都真去读内存，白白变慢。 */
static u32 s_tick_ms = 0U;
static void (*s_1ms_hook)(void) = 0;

//1ms 心跳初始化：配 TIM7 + 开更新中断 + 使能 NVIC
//上电调一次就够，重复调也只是把计数从头开始
void Tick_Init(void)
{
	TIM_TimeBaseInitTypeDef time_base;
	NVIC_InitTypeDef nvic;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);   //TIM7 时钟（APB1）

	//时基：84MHz / 84 = 1MHz，计满 1000 个就是 1ms
	TIM_TimeBaseStructInit(&time_base);
	time_base.TIM_Prescaler     = TICK_PSC;
	time_base.TIM_Period        = TICK_ARR;
	time_base.TIM_CounterMode   = TIM_CounterMode_Up;
	time_base.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM7, &time_base);

	//先清一次标志再开中断，免得刚使能就补一次假中断
	TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
	TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);
	TIM_Cmd(TIM7, ENABLE);

	//优先级给最低档：STEP 脉冲（1）、Z/PWM 捕获（2）、编码器 A/B（3/0）都比它高
	nvic.NVIC_IRQChannel                   = TIM7_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = TICK_IRQ_PREEMPT;
	nvic.NVIC_IRQChannelSubPriority        = TICK_IRQ_SUB;
	nvic.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&nvic);
}

//读心跳：从上电到现在一共多少毫秒
u32 Tick_Get(void)
{
	return s_tick_ms;
}

//算时间差。start 是之前用 Tick_Get() 记下的时刻
/* 用无符号相减是【故意】的：s_tick_ms 跑满 49.7 天会从 0xFFFFFFFF 绕回 0，
   那一刻 now 很小、start 很大，直接相减会得到一个负的天文数字；
   而无符号的 (u32)(now - start) 算出来仍然是正确的间隔。
   这就是 tick.h 里反复强调"别自己写 now - t0"的原因。 */
u32 Tick_Elapsed(u32 start)
{
	return (u32)(Tick_Get() - start);
}

void Tick_Set1msHook(Tick1msHook_t fn)
{
	s_1ms_hook = fn;
}

//TIM7 更新中断（由 stm32f4xx_it.c 的 TIM7_IRQHandler 转发进来）
/* 中断里只干一件事：加一。
   这里不调用 TIM_GetITStatus()，直接读 SR 寄存器——那个函数层层判断
   最后还是读这一位，1ms 一次的频率上没必要为它多花时间。 */
void Tick_IRQHandler(void)
{
	if ((TIM7->SR & TIM_SR_UIF) != 0U)
	{
		TIM7->SR = (u16)~TIM_SR_UIF;    //写 0 清标志（rc_w0 位）
		s_tick_ms++;
		if (s_1ms_hook != 0)
		{
			s_1ms_hook();
		}
	}
}
