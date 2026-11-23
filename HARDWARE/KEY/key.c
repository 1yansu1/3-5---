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
//长按通过 KEY_SetLongPressHandler() 注册的回调通知

/* 长按回调，默认没有 */
static KEY_LongPressHandler_t s_long_handler = 0;

void KEY_SetLongPressHandler(KEY_LongPressHandler_t fn)
{
	s_long_handler = fn;
}

/* PA0 按键（K1，高电平有效）：
   - 短按：松开时返回 1（原来的 K1 动作）；
   - 按住 1.2 秒：回调 stage = 1；
   - 按住 3.0 秒：回调 stage = 2；
   - 长按松开不再返回 1，避免又触发一次 K1。
   mode 参数保留只为兼容旧调用，当前工程只调 KEY_Scan(0)。 */
u8 KEY_Scan(u8 mode)
{
	static u8  stable     = 0U;     /* 消抖后电平：1=按下，0=松开 */
	static u8  raw_last   = 0U;
	static u8  long1_done = 0U;
	static u8  long2_done = 0U;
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
			long1_done = 0U;
			long2_done = 0U;
		}
		else                        /* 松开 */
		{
			u32 held = Tick_Elapsed(press_tick);

			if (held >= KEY_VERY_LONG_PRESS_MS)
			{
				/* 主循环被卡住、长按分支没来得及跑：这里补上 */
				if (long1_done == 0U)
				{
					long1_done = 1U;
					if (s_long_handler != 0) { s_long_handler(1U); }
				}
				if (long2_done == 0U)
				{
					long2_done = 1U;
					if (s_long_handler != 0) { s_long_handler(2U); }
				}
			}
			else if (held >= KEY_LONG_PRESS_MS)
			{
				if (long1_done == 0U)
				{
					long1_done = 1U;
					if (s_long_handler != 0) { s_long_handler(1U); }
				}
			}
			else if (held >= KEY_SHORT_MIN_MS)
			{
				return 1U;          /* 短按：交给原来的 K1 流程 */
			}
		}
	}
	else if (stable == 1U)          /* 按住中 */
	{
		if ((long1_done == 0U) && (Tick_Elapsed(press_tick) >= KEY_LONG_PRESS_MS))
		{
			long1_done = 1U;
			if (s_long_handler != 0)
			{
				s_long_handler(1U);
			}
		}
		else if ((long2_done == 0U) && (Tick_Elapsed(press_tick) >= KEY_VERY_LONG_PRESS_MS))
		{
			long2_done = 1U;
			if (s_long_handler != 0)
			{
				s_long_handler(2U);
			}
		}
	}

	return 0U;
}

/* PE1 启动键：20ms 消抖，按下的那一刻返回 1（只返回一次）。
   和 PA0 的 K1 一样，不在这里做长按判断。 */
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
