#include "led.h" 
//////////////////////////////////////////////////////////////////////////////////	 

//STM32F407开发板
//LED驱动代码	   
						  
////////////////////////////////////////////////////////////////////////////////// 	 

//初始化PE0   并使能这个口的时钟
//（引脚从 PA1 挪到了 PE0，PA1 让给电机B 的 PWMB），详见 led.h
//LED IO初始化
void LED_Init(void)
{
  GPIO_InitTypeDef  GPIO_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);//使能GPIOE时钟

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;//LED2对应IO口
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//普通输出模式
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//推挽输出
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉
  GPIO_Init(GPIOE, &GPIO_InitStructure);//初始化GPIO

	GPIO_SetBits(GPIOE,GPIO_Pin_0);//PE0  设置高，灯灭

}






