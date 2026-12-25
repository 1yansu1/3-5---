#include "servo.h"
//////////////////////////////////////////////////////////////////////////////////

//STM32F407开发板
//3 路舵机 PWM：TIM4 部分重映射 --> PD12(CH1) / PD13(CH2) / PD14(CH3)
//引脚为什么这么选、车占了哪些脚，见 servo.h 文件头第二节

//TIM4挂在APB1上，PCLK1=42MHz，APB1分频系数不为1时定时器时钟要x2，所以TIM4CLK=84MHz
//84MHz / 84 = 1MHz，1个计数就是1us，装20000个 --> 20ms一帧 --> 50Hz
//1个计数就是1us，所以CCR里的数值就是高电平的微秒数

//////////////////////////////////////////////////////////////////////////////////

//引脚 / 通道表，顺序和 servo.h 里的舵机编号一一对应
static GPIO_TypeDef *const s_port[SERVO_COUNT] = SERVO_PORT_LIST;
static const u16           s_pin [SERVO_COUNT] = SERVO_PIN_LIST;
static const u8            s_src [SERVO_COUNT] = SERVO_PINSRC_LIST;
static const u16           s_ch  [SERVO_COUNT] = SERVO_CHANNEL_LIST;

//每一路的行程保护（夹角度用）
static const float s_amin[SERVO_COUNT] = SERVO_ANGLE_MIN_LIST;
static const float s_amax[SERVO_COUNT] = SERVO_ANGLE_MAX_LIST;

//每一路舵机的满量程角度（1/2 号 359°，3 号 180°），换算脉宽用
static const float s_full[SERVO_COUNT] = SERVO_FULL_ANGLE_LIST;

//每一路的最小/最大脉宽（3 路都 500~2500us）
static const float s_pmin[SERVO_COUNT] = SERVO_MIN_PULSE_US_LIST;
static const float s_pmax[SERVO_COUNT] = SERVO_MAX_PULSE_US_LIST;

//上一次设定的角度（夹过边界的），只给 Servo_GetAngle 用
static float s_angle[SERVO_COUNT];

/*======================== 内部小工具 ========================*/

//按通道号分发：初始化一个输出比较通道
//标准库没有"传通道号进去"的版本，只能这么手写一个分发
static void Servo_OcInit(TIM_OCInitTypeDef *oc, u16 ch)
{
	switch (ch)
	{
		case TIM_Channel_1: TIM_OC1Init(SERVO_TIM, oc); break;
		case TIM_Channel_2: TIM_OC2Init(SERVO_TIM, oc); break;
		case TIM_Channel_3: TIM_OC3Init(SERVO_TIM, oc); break;
		case TIM_Channel_4: TIM_OC4Init(SERVO_TIM, oc); break;
		default: break;
	}
}

//按通道号分发：打开CCR预装载
static void Servo_OcPreloadConfig(u16 ch)
{
	switch (ch)
	{
		case TIM_Channel_1: TIM_OC1PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable); break;
		case TIM_Channel_2: TIM_OC2PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable); break;
		case TIM_Channel_3: TIM_OC3PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable); break;
		case TIM_Channel_4: TIM_OC4PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable); break;
		default: break;
	}
}

//按通道号分发：写比较值
static void Servo_SetCompareByCh(u16 ch, u16 ccr)
{
	switch (ch)
	{
		case TIM_Channel_1: TIM_SetCompare1(SERVO_TIM, ccr); break;
		case TIM_Channel_2: TIM_SetCompare2(SERVO_TIM, ccr); break;
		case TIM_Channel_3: TIM_SetCompare3(SERVO_TIM, ccr); break;
		case TIM_Channel_4: TIM_SetCompare4(SERVO_TIM, ccr); break;
		default: break;
	}
}

//把一个角度夹到这一路的合法范围内
//不用 if 判断而是用 !(x>=lo) 这种写法，是为了顺手把 NaN 也夹住：
//NaN和任何数比较都是假，所以 !(NaN>=lo) 和 !(NaN<=hi) 同时成立，
//NaN会被夹到上边界，而不会一路走到 (u16)NaN 那种未定义行为
static float Servo_ClampAngle(u8 id, float Angle)
{
	if (!(Angle >= s_amin[id]))
	{
		Angle = s_amin[id];
	}

	if (!(Angle <= s_amax[id]))
	{
		Angle = s_amax[id];
	}

	return Angle;
}

//角度换算成CCR值（单位us）
//注意写成"先乘后除"：Angle*(MAX-MIN)/s_full[id]
//换个顺序先除的话，整数截断误差会被放大
static u16 Servo_AngleToCCR(u8 id, float Angle)
{
	float pulse;

	Angle = Servo_ClampAngle(id, Angle);

	pulse = s_pmin[id]
	      + Angle * (s_pmax[id] - s_pmin[id]) / s_full[id];

	//再夹一次脉宽：万一有人把 SERVO_ANGLE_MAX_LIST 填得比
	//s_full[id] 还大，这一步兜底，不让它超出舵机能接受的范围
	if (!(pulse >= s_pmin[id]))
	{
		pulse = s_pmin[id];
	}

	if (!(pulse <= s_pmax[id]))
	{
		pulse = s_pmax[id];
	}

	return (u16)pulse;
}

/*======================== 对外接口 ========================*/

//舵机初始化
//每一路停在 SERVO_DEFAULT_ANGLE_LIST 里指定的角度
//PWM模式1 + 高电平有效：CNT < CCR 时输出高电平，高电平长度就是CCR微秒数
//注意不能改成 TIM_OCPolarity_Low，那是给反相驱动LED用的，接舵机上会反相，
//CCR=600 会输出 19.4ms 的高电平，舵机直接冲到一端的机械限位上堵转
void Servo_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	const float def_angle[SERVO_COUNT] = SERVO_DEFAULT_ANGLE_LIST;
	u8 i;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);    //TIM4时钟使能（APB1）
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);   //使能PORTD时钟

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;            //复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;      //速度100MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;          //复用推挽输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;            //上拉

	//把 PD12/PD13/PD14 接到 TIM4 的三个通道上，并按默认角度记下状态
	for (i = 0U; i < SERVO_COUNT; i++)
	{
		GPIO_PinAFConfig(s_port[i], s_src[i], SERVO_AF);    //PD12~PD14 复用为 TIM4
		GPIO_InitStructure.GPIO_Pin = s_pin[i];
		GPIO_Init(s_port[i], &GPIO_InitStructure);

		s_angle[i] = Servo_ClampAngle(i, def_angle[i]);
	}

	//时基：1MHz 计数，计满 20000 个就是一帧 20ms
	TIM_TimeBaseStructure.TIM_Prescaler = SERVO_PSC;
	TIM_TimeBaseStructure.TIM_Period = SERVO_ARR;
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(SERVO_TIM, &TIM_TimeBaseStructure);

	//注意要用 TIM_OCStructInit 把结构体填成默认值，再改要用的那几项
	//TIM_OCxInit 本身不写结构体里没赋值的项，不初始化会带进栈上的垃圾值
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;   //高电平有效

	//直接把上电角度算成CCR写进 TIM_Pulse，不要先写 1500 再调
	//因为CCR是预装载的，之后修改要等下一个更新事件（20ms后）才生效，
	//先把角度定下来的话，上电第 1 帧就是正确位置，舵机不会先点一下头
	for (i = 0U; i < SERVO_COUNT; i++)
	{
		TIM_OCInitStructure.TIM_Pulse = Servo_AngleToCCR(i, s_angle[i]);
		Servo_OcInit(&TIM_OCInitStructure, s_ch[i]);
		Servo_OcPreloadConfig(s_ch[i]);                     //CCR预装载
	}

	TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);                //ARPE使能

	//使能定时器。到这一步三个舵机才开始收脉冲，前面的配置不会输出任何波形
	TIM_Cmd(SERVO_TIM, ENABLE);
}

//设置某个舵机的角度，Angle 取该路的 SERVO_ANGLE_MIN/MAX_LIST 之间
void Servo_SetAngle(ServoId_t id, float Angle)
{
	u8 i = (u8)id;
	float new_angle;
	float diff;

	//编号越界就什么都不做。宁可不动，也不要让 s_amin[i] 越界去读别的内存
	if (i >= SERVO_COUNT)
	{
		return;
	}

	new_angle = Servo_ClampAngle(i, Angle);
	diff = new_angle - s_angle[i];

	//变化小于死区就不重写 CCR：避免浮点/插值末段的小数位让脉宽来回跳 1us，
	//舵机在目标附近来回找位置产生抖动和嗡嗡声
	if ((diff < SERVO_CMD_DEADBAND_DEG) && (diff > -SERVO_CMD_DEADBAND_DEG))
	{
		return;
	}

	s_angle[i] = new_angle;
	Servo_SetCompareByCh(s_ch[i], Servo_AngleToCCR(i, new_angle));
}

//强制设置角度：不管差多少都重写 CCR（绕过死区）
void Servo_SetAngleForce(ServoId_t id, float Angle)
{
	u8 i = (u8)id;

	if (i >= SERVO_COUNT)
	{
		return;
	}

	s_angle[i] = Servo_ClampAngle(i, Angle);
	Servo_SetCompareByCh(s_ch[i], Servo_AngleToCCR(i, Angle));
}

//三个舵机一起设成同一个角度
void Servo_SetAngleAll(float Angle)
{
	u8 i;

	for (i = 0U; i < SERVO_COUNT; i++)
	{
		Servo_SetAngle((ServoId_t)i, Angle);
	}
}

//读回上一次设定的角度（已经夹过边界）
float Servo_GetAngle(ServoId_t id)
{
	u8 i = (u8)id;

	if (i >= SERVO_COUNT)
	{
		return 0.0f;
	}

	return s_angle[i];
}
