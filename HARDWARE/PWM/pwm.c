#include "pwm.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 四路 D24A / TB6612 电机驱动（TIM2 四通道 PWM）
//
//接线的来龙去脉、为什么按键和 LED 让了位、四路的脚分别是什么，
//全写在 pwm.h 的文件头，这里不重复。
//
//D24A 模块那一侧：
//   VM  接电池正极（12V 那套），VCC 接 3.3V/5V 逻辑电源
//   GND 和单片机 GND 必须共地，否则电机乱转或者干脆不动
//   STBY 跳帽接 3.3V（高电平使能，不占 IO）
//////////////////////////////////////////////////////////////////////////////////

/* 把"越大越快"的速度换成 CCR 值。
   原工程 OC 极性是低，CCR 越大输出高电平越少 —— 所以这里翻一下。
   调用前 speed 必须已经限幅到 0 ~ MOTOR_PWM_PERIOD。 */
static u16 Motor_SpeedToCcr(u16 spd)
{
#if (MOTOR_PWM_ACTIVE_LOW != 0)
	return (u16)(MOTOR_PWM_PERIOD - spd);
#else
	return spd;
#endif
}

//TIM2 PWM 初始化：一次把四个通道全配好
//arr：自动重装载值（传 MOTOR_PWM_ARR）
//psc：预分频系数（传 MOTOR_PWM_PSC）
//只有 MOTOR_ENABLE_x 为 1 的那几路才会去动 GPIO，其余只开定时器通道，不占脚
void TIM2_PWM_Init(u32 arr,u32 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure;             //GPIO初始化结构体
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;   //定时器时基初始化结构体
	TIM_OCInitTypeDef TIM_OCInitStructure;           //输出比较(PWM)初始化结构体
	u16 pwm_pins = 0;                                //这一轮要配成复用的 PA 脚

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);    //使能TIM2时钟(APB1总线)
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE);   //使能GPIOA时钟

	//===== 复用映射：只对"放开的那几路"下手 =====
	//没放开的那几路不配 GPIO，引脚保持原样（比如给别的模块用）
#if MOTOR_ENABLE_A
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource5,GPIO_AF_TIM2);  //PA5  -> TIM2_CH1 (PWMA)
	pwm_pins |= GPIO_Pin_5;                                //PA0 留给板载按键，见 pwm.h
#endif
#if MOTOR_ENABLE_B
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource1,GPIO_AF_TIM2);  //PA1  -> TIM2_CH2 (PWMB)
	pwm_pins |= GPIO_Pin_1;
#endif
#if MOTOR_ENABLE_C
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource2,GPIO_AF_TIM2);  //PA2  -> TIM2_CH3 (PWMC)
	pwm_pins |= GPIO_Pin_2;
#endif
#if MOTOR_ENABLE_D
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource3,GPIO_AF_TIM2);  //PA3  -> TIM2_CH4 (PWMD)
	pwm_pins |= GPIO_Pin_3;
#endif

	//一个脚都没放开就别去动 GPIOA 了
	if(pwm_pins != 0)
	{
		GPIO_InitStructure.GPIO_Pin = pwm_pins;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;        //复用功能模式
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;  //输出速度100MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;      //推挽输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;        //上拉
		GPIO_Init(GPIOA,&GPIO_InitStructure);
	}

	//===== 定时器时基 =====
	TIM_TimeBaseStructure.TIM_Prescaler = psc;                  //预分频值
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //向上计数
	TIM_TimeBaseStructure.TIM_Period = arr;                     //自动重装载值
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;     //时钟不分频
	TIM_TimeBaseInit(TIM2,&TIM_TimeBaseStructure);

	//===== 四个通道的输出比较配置（一样的参数，只是通道号不同） =====
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;             //PWM模式1：CNT<CCR 时输出有效
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //比较输出使能
	TIM_OCInitStructure.TIM_OCPolarity = MOTOR_PWM_ACTIVE_LOW ? TIM_OCPolarity_Low
	                                                         : TIM_OCPolarity_High;

	TIM_OC1Init(TIM2,&TIM_OCInitStructure);   //CH1 -> PA5  PWMA（左上）
	TIM_OC1PreloadConfig(TIM2,TIM_OCPreload_Enable);

	TIM_OC2Init(TIM2,&TIM_OCInitStructure);   //CH2 -> PA1  PWMB（左下）
	TIM_OC2PreloadConfig(TIM2,TIM_OCPreload_Enable);

	TIM_OC3Init(TIM2,&TIM_OCInitStructure);   //CH3 -> PA2  PWMC（右下）
	TIM_OC3PreloadConfig(TIM2,TIM_OCPreload_Enable);

	TIM_OC4Init(TIM2,&TIM_OCInitStructure);   //CH4 -> PA3  PWMD（右上）
	TIM_OC4PreloadConfig(TIM2,TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM2,ENABLE);        //ARR预装载使能，运行时改ARR立即生效

	//先全部刹车：方向脚还没配之前，CCR 全是 0，对应"满速"，
	//所以这里必须先把 CCR 压到 0 占空比那一侧，再启动定时器。
	Motor_SetCcr(MOTOR_leftup,Motor_SpeedToCcr(0));
	Motor_SetCcr(MOTOR_leftdown,Motor_SpeedToCcr(0));
	Motor_SetCcr(MOTOR_rightdown,Motor_SpeedToCcr(0));
	Motor_SetCcr(MOTOR_rightup,Motor_SpeedToCcr(0));

	TIM_Cmd(TIM2,ENABLE);                     //使能TIM2，开始计数
}

//四路方向脚初始化：PC13/PC1、PB12/PB13、PB0/PB1、PC2/PC3 全配成推挽输出
//只有 MOTOR_ENABLE_x 为 1 的那几路才配，其余一根都不碰
//配完立即全部刹车，避免上电瞬间电机自己转起来
void Motor_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;   //GPIO初始化结构体

	//方向脚散布在 GPIOB / GPIOC 上，两个时钟都开（重复开没关系）
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;           //输出模式
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;      //速度100MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;            //上拉

#if MOTOR_ENABLE_A
	//左上（驱动板A路）方向：PC13(AIN1)、PC1(AIN2)
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_1;
	GPIO_Init(GPIOC,&GPIO_InitStructure);
#endif

#if MOTOR_ENABLE_B
	//左下（驱动板B路）方向：PB12(BIN1)、PB13(BIN2)
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;
	GPIO_Init(GPIOB,&GPIO_InitStructure);
#endif

#if MOTOR_ENABLE_C
	//右下（驱动板C路）方向：PB0(CIN1)、PB1(CIN2)
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_Init(GPIOB,&GPIO_InitStructure);
#endif

#if MOTOR_ENABLE_D
	//右上（驱动板D路）方向：PC2(DIN1)、PC3(DIN2)
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3;
	GPIO_Init(GPIOC,&GPIO_InitStructure);
#endif

	Motor_BrakeAll();   //上电先全部刹车
}

//设置某一路的转向
//dir：0 = 让这个轮子往后，1 = 让这个轮子往前
//"前/后"是相对车头说的，不是相对电机线说的 —— 四个轮子在车上装的方向
//不一样（常见的是前后两个电机对着装），所以这里先把 MOTOR_xxx_INVERT
//取反一次，再决定方向脚怎么给。哪一路标反了改 pwm.h 里那个 0/1 即可。
void Motor_SetDir(MotorId_t id,u8 dir)
{
	switch(id)
	{
		case MOTOR_leftup:
			if(dir ^ MOTOR_leftup_INVERT){ MOTOR_AIN1_H; MOTOR_AIN2_L; }  //AIN1=1 AIN2=0
			else                         { MOTOR_AIN1_L; MOTOR_AIN2_H; }  //AIN1=0 AIN2=1
			break;

		case MOTOR_leftdown:
			if(dir ^ MOTOR_leftdown_INVERT){ MOTOR_BIN1_H; MOTOR_BIN2_L; }
			else                           { MOTOR_BIN1_L; MOTOR_BIN2_H; }
			break;

		case MOTOR_rightdown:
			if(dir ^ MOTOR_rightdown_INVERT){ MOTOR_CIN1_H; MOTOR_CIN2_L; }
			else                            { MOTOR_CIN1_L; MOTOR_CIN2_H; }
			break;

		case MOTOR_rightup:
			if(dir ^ MOTOR_rightup_INVERT){ MOTOR_DIN1_H; MOTOR_DIN2_L; }
			else                          { MOTOR_DIN1_L; MOTOR_DIN2_H; }
			break;

		default:
			break;   //编号不对，什么都不做
	}
}

//直接写某一路的 CCR（0 ~ MOTOR_PWM_PERIOD），和原来的 MOTORA_PWM() 一回事
//注意：受 OC 极性影响，CCR 越大输出高电平越少、电机越慢。
//想要"数值越大越快"请用 Motor_SetSpeed()
void Motor_SetCcr(MotorId_t id,u16 ccr)
{
	if(ccr > MOTOR_PWM_PERIOD){ ccr = MOTOR_PWM_PERIOD; }   //限幅

	switch(id)
	{
		case MOTOR_leftup:    TIM_SetCompare1(TIM2,ccr); break;
		case MOTOR_leftdown:  TIM_SetCompare2(TIM2,ccr); break;
		case MOTOR_rightdown: TIM_SetCompare3(TIM2,ccr); break;
		case MOTOR_rightup:   TIM_SetCompare4(TIM2,ccr); break;
		default: break;
	}
}

//带符号速度：正 = 往前、负 = 往后、0 = 刹车
//|speed| 越大越快，范围 ±MOTOR_SPEED_MAX，超出去自动限住
void Motor_SetSpeed(MotorId_t id,s16 speed)
{
	u16 mag;   //速度的绝对值

	if(speed > (s16)MOTOR_SPEED_MAX){ speed = (s16)MOTOR_SPEED_MAX; }
	if(speed < -(s16)MOTOR_SPEED_MAX){ speed = -(s16)MOTOR_SPEED_MAX; }

	if(speed == 0)
	{
		Motor_Brake(id);   //速度为 0 = 刹车，而不是"慢慢转"
		return;
	}

	mag = (u16)((speed > 0) ? speed : -speed);

	Motor_SetDir(id,(speed > 0) ? 1U : 0U);      //先定方向
	Motor_SetCcr(id,Motor_SpeedToCcr(mag));      //再给速度
}

//某一路刹车。默认两个方向脚都拉低（原来一直这么写的）；
//但 TB6612 真值表里"两个都拉低 + PWM 为高"是输出断开（滑行），只有
//"两个都拉高"才是真短路制动 —— 为什么、代价是什么、实测症状什么样，
//见 pwm.h 里 MOTOR_STOP_SHORT_BRAKE 那一大段。这里两种都实现，宏切换。
//注意：这里都不动 CCR。想连速度一起清掉，用 Motor_SetSpeed(id,0)
void Motor_Brake(MotorId_t id)
{
#if (MOTOR_STOP_SHORT_BRAKE != 0)
	/* 短路制动：绕组被短接，转速越高刹车力越大，几乎立刻停住 */
	switch(id)
	{
		case MOTOR_leftup:    MOTOR_AIN1_H; MOTOR_AIN2_H; break;
		case MOTOR_leftdown:  MOTOR_BIN1_H; MOTOR_BIN2_H; break;
		case MOTOR_rightdown: MOTOR_CIN1_H; MOTOR_CIN2_H; break;
		case MOTOR_rightup:   MOTOR_DIN1_H; MOTOR_DIN2_H; break;
		default: break;
	}
#else
	switch(id)
	{
		case MOTOR_leftup:    MOTOR_AIN1_L; MOTOR_AIN2_L; break;
		case MOTOR_leftdown:  MOTOR_BIN1_L; MOTOR_BIN2_L; break;
		case MOTOR_rightdown: MOTOR_CIN1_L; MOTOR_CIN2_L; break;
		case MOTOR_rightup:   MOTOR_DIN1_L; MOTOR_DIN2_L; break;
		default: break;
	}
#endif
}

//四路一起刹车
void Motor_BrakeAll(void)
{
	Motor_Brake(MOTOR_leftup);
	Motor_Brake(MOTOR_leftdown);
	Motor_Brake(MOTOR_rightdown);
	Motor_Brake(MOTOR_rightup);
}

/* 短路制动：两根输入都拉高，TB6612 进入 short brake。
   和 Motor_Brake 的区别：那个受 MOTOR_STOP_SHORT_BRAKE 配置控制（默认是“断开/滑行”），
   这个是给锁轮用的，不管配置，直接短接绕组，停住时也有保持力。 */
void Motor_ShortBrake(MotorId_t id)
{
	switch(id)
	{
		case MOTOR_leftup:    MOTOR_AIN1_H; MOTOR_AIN2_H; break;
		case MOTOR_leftdown:  MOTOR_BIN1_H; MOTOR_BIN2_H; break;
		case MOTOR_rightdown: MOTOR_CIN1_H; MOTOR_CIN2_H; break;
		case MOTOR_rightup:   MOTOR_DIN1_H; MOTOR_DIN2_H; break;
		default: break;
	}
}

/* 四路一起短路制动：转弯到位后停稳阶段用，比松开滑行止得准 */
void Motor_ShortBrakeAll(void)
{
	Motor_ShortBrake(MOTOR_leftup);
	Motor_ShortBrake(MOTOR_leftdown);
	Motor_ShortBrake(MOTOR_rightdown);
	Motor_ShortBrake(MOTOR_rightup);
}
