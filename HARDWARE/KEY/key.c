#include "key.h"
#include "delay.h"
#include "tick.h" 
//////////////////////////////////////////////////////////////////////////////////	 

// STM32F407开发板
//按键输入驱动代码	   
							  
////////////////////////////////////////////////////////////////////////////////// 	 

//按键初始化函数
void KEY_Init(void)
{
	
	GPIO_InitTypeDef  GPIO_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);//使能GPIOA,时钟


  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;//WK_UP对应引脚PA0--K1按键
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;//普通输入模式
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100M
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN ;//下拉
  GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA0

  /* 启停区 2 的启动按键 PE1（普通输入，按下有效） */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
#if (KEY2_ACTIVE_LOW != 0)
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
#else
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
#endif
  GPIO_Init(GPIOE, &GPIO_InitStructure);


} 
//按键处理函数
//返回按键值
//mode 参数保留兼容旧调用，当前工程只调 KEY_Scan(0)
//返回 0 = 没有短按；1 = 短按（松开时）
/* PA0 按键（K1，高电平有效）：
   按下消抖，松开时如果按住时间 >= KEY_SHORT_MIN_MS，返回 1（原来的 K1 动作）。 */
u8 KEY_Scan(u8 mode)
{
	static u8  stable     = 0U;     /* 消抖后电平：1=按下，0=松开 */
	static u8  raw_last   = 0U;
	static u32 edge_tick  = 0U;
	static u32 press_tick = 0U;
	u8 raw;

	(void)mode;

	raw = WK_UP;

	if (raw != raw_last)
	{
		raw_last  = raw;
		edge_tick = Tick_Get();
		return 0U;
	}

	if ((raw != stable) && (Tick_Elapsed(edge_tick) >= KEY_DEBOUNCE_MS))
	{
		stable = raw;

		if (stable == 1U)           /* 按下 */
		{
			press_tick = Tick_Get();
		}
		else                        /* 松开 */
		{
			if (Tick_Elapsed(press_tick) >= KEY_SHORT_MIN_MS)
			{
				return 1U;          /* 短按：交给原来的 K1 流程 */
			}
		}
	}

	return 0U;
}

/* PE1 启动键：20ms 消抖，按下的那一刻返回 1（只返回一次）。
   和 PA0 的 K1 一样，这里只做消抖和按下判断。 */
u8 KEY2_Scan(void)
{
	static u8  stable    = 0U;      /* 消抖后电平：1 = 按下 */
	static u8  raw_last  = 0U;
	static u32 edge_tick = 0U;
	u8 raw;

#if (KEY2_ACTIVE_LOW != 0)
	raw = (KEY2_PIN == Bit_RESET) ? 1U : 0U;
#else
	raw = (KEY2_PIN != Bit_RESET) ? 1U : 0U;
#endif

	if (raw != raw_last)
	{
		raw_last  = raw;
		edge_tick = Tick_Get();
		return 0U;
	}

	if ((raw != stable) && (Tick_Elapsed(edge_tick) >= KEY_DEBOUNCE_MS))
	{
		stable = raw;
		if (stable == KEY2_PRES)
		{
			return 1U;
		}
	}

	return 0U;
}
