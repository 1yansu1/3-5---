#ifndef __USART_H
#define __USART_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 
//////////////////////////////////////////////////////////////////////////////////	 

//STM32开发板
//串口1初始化		   

////////////////////////////////////////////////////////////////////////////////// 	
#define USART_REC_LEN  			200  	//定义最大接收字节数 200
/* 【2026-10-11 改成 0】
   这个开关一开，usart.c 里就会编进一个 USART1_IRQHandler —— 和
   HARDWARE/USART/usart1.c 里那个重名，两个一起加进工程会报“重复定义”。
   而 usart.c 那套是“等回车才收一行”的老套路（uart_init + USART_RX_STA
   + printf），本工程从头到尾没人调过 uart_init()，也没用过
   printf / USART_RX_BUF，所以直接关掉，把 USART1 的中断让给
   HARDWARE/USART/usart1.c（新加的接收口 PA9/PA10）。
   真要回去用 printf：这里改回 1，同时把 usart1.c 从工程里移出去。 */
#define EN_USART1_RX 			0		//使能（1）/禁止（0）串口1接收
	  	
extern u8  USART_RX_BUF[USART_REC_LEN]; //接收缓冲,最大USART_REC_LEN个字节.末字节为换行符 
extern u16 USART_RX_STA;         		//接收状态标记	
//如果想串口中断接收，请不要注释以下宏定义
void uart_init(u32 bound);
#endif


