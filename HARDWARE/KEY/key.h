#ifndef __KEY_H
#define __KEY_H	 
#include "sys.h" 
//////////////////////////////////////////////////////////////////////////////////	 

//STM32F407开发板
//按键输入驱动
								  
////////////////////////////////////////////////////////////////////////////////// 	 

/* 引脚保持 PA0 不变（板载 K1 按键）。
   电机A 的 PWMA 本来按桌面《电机引脚定义表》是 PA0，为了让出这一根，
   已经改到 PA5 上了（TIM2_CH1 只有 PA0/PA5/PA15 三个落脚点，
   PA15 是板载 W25QXX Flash 占的），详见 pwm.h 文件头。 */

/*下面的方式是通过直接操作库函数方式读取IO*/
#define WK_UP 	GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_0)	//PA0--对应K1按键


/*下面方式是通过位带操作方式读取IO*/
/*
#define WK_UP 	PAin(0)		//PA0
*/


#define WKUP_PRES   1

/* 启停区 2 的启动按键：PE1。
   默认按“按键接 GND、内部上拉”处理（按下读到低电平）；
   如果实际是接 3.3V、下拉，把 KEY2_ACTIVE_LOW 改成 0。 */
#define KEY2_ACTIVE_LOW     1
#define KEY2_PIN            GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_1)
#define KEY2_PRES           1

u8 KEY2_Scan(void);     /* 消抖后按下沿返回 1，一次按下只返回一次 */

void KEY_Init(void);	//IO初始化
u8 KEY_Scan(u8);  		//按键扫描函数	



/* 长按时间阈值（按需改） */
#define KEY_DEBOUNCE_MS         20U     /* 消抖时间 */
#define KEY_SHORT_MIN_MS        30U     /* 短按最短按住时间 */
#define KEY_LONG_PRESS_MS       1200U   /* 按住这么久算“长按”（stage 1） */
#define KEY_VERY_LONG_PRESS_MS  3000U   /* 按住这么久算“超长按”（stage 2） */

/* 长按回调。stage = 1：按住 KEY_LONG_PRESS_MS；stage = 2：按住 KEY_VERY_LONG_PRESS_MS。
   在 KEY_Scan() 里调用，回调里不要做太久的事。 */
typedef void (*KEY_LongPressHandler_t)(u8 stage);
void KEY_SetLongPressHandler(KEY_LongPressHandler_t fn);

#endif
