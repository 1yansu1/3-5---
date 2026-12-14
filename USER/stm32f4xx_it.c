/**
  ******************************************************************************
  * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c 
  * @author  MCD Application Team
  * @version V1.4.0
  * @date    04-August-2014
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2014 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software 
  * distributed under the License is distributed on an "AS IS" BASIS, 
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"
#include "stepper.h"
#include "stepper_encoder.h"
#include "wheel_encoder.h"      /* 车的四个轮子编码器（E2/E4 走外部中断，要在这里转发） */
#include "usart1.h"            /* 串口屏（PA9=TX 发给屏 / PA10=RX 收屏的触摸事件）：文件末尾的 USART1_IRQHandler 转发它的中断 */
#include "usart3.h"            /* 串口3 接收（PD8/PD9）：文件末尾的 USART3_IRQHandler 转发它的中断 */
#include "uart5.h"            /* UART5 接收（PC12/PD2）：文件末尾的 UART5_IRQHandler 转发它的中断 */
#include "x42s.h"            /* X42S 反馈串口：USART2 PD5/PD6、UART4 PC10/PC11 */
#include "wheel_x42s.h"      /* 底盘四个 X42S 步进：USART6 PC6=TX / PC7=RX */
#include "tick.h"
#include "imu.h"               /* 1ms 系统心跳（TIM7） */
#include "app_config.h"        /* STEPPER_DEMO_ENABLE, radar UART selection */
#include "radar_uart_port.h"   /* radar on USART2 PD5/PD6 */


/** @addtogroup Template_Project
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Memory Manage exception.
  * @param  None
  * @retval None
  */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Bus Fault exception.
  * @param  None
  * @retval None
  */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Usage Fault exception.
  * @param  None
  * @retval None
  */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
}

/**
  * @brief  This function handles Debug Monitor exception.
  * @param  None
  * @retval None
  */
void DebugMon_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{
 
}

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
  * @brief  TIM1 捕获比较中断：STEP 脉冲的节拍就靠它，每翻转一次进一次。
  *         处理函数在 stepper.c 里，这里只是转发。
  */
void TIM1_CC_IRQHandler(void)
{
    Stepper_IRQHandler();
}

/**
  * @brief  外部中断线 [15:10]：车上 E2 编码器的 A 相（PA15）。
  *         X42S 使用内部编码器（STEPPER_ENCODER_ENABLE=0），
  *         原来的步进 A/B 线 10~13 不再配置。
  */
void EXTI15_10_IRQHandler(void)
{
    /* IMU software UART start bit on PD11 (EXTI line 11). */
    IMU_SoftUart_ExtiIRQHandler();

    /* 车的编码器先跑：它只读一次 EXTI->PR，先处理就不怕后面的把标志清掉 */
    WheelEncoder_ExtiIRQHandler();

#if (STEPPER_ENCODER_ENABLE != 0) && ENCODER_AB_SOFTWARE
    Encoder_AB_IRQHandler();        /* X42S 不接外部编码器，实际不会进来 */
#endif
}

/**
  * @brief  外部中断线 [9:5]：车上 E4 编码器的 A/B（PB6 / PB7）。
  *         X42S 使用内部编码器（STEPPER_ENCODER_ENABLE=0），
  *         原来的步进 Z 相 PD5/PD6 不再配置，不会和 E4 抢线。
  */
void EXTI9_5_IRQHandler(void)
{
    WheelEncoder_ExtiIRQHandler();  /* 车的 E4：PB6 / PB7（线 6 / 线 7） */

#if STEPPER_ENCODER_ENABLE
    Encoder_Z_IRQHandler();         /* 旧 MS42CG 的 Z 相，X42S 不用 */
#endif
}

/**
  * @brief  TIM1 更新 / TIM10 中断。X42S 不使用外部编码器 PWM，
  *         TIM10 不再初始化；这个入口保留，避免以后启用旧编码器时漏接。
  */
void TIM1_UP_TIM10_IRQHandler(void)
{
#if STEPPER_ENCODER_ENABLE
    EncoderPwm_IRQHandler();
#endif
}

/**
  * @brief  外部中断线 3：车上 E2 编码器的 B 相（PB3）。
  *         EXTI 的线号只认引脚号、不认端口，PB3 就是线 3，挤不进 15:10 那个
  *         向量里，所以单独占一个向量。处理函数在 wheel_encoder.c 里。
  */
void EXTI3_IRQHandler(void)
{
    WheelEncoder_ExtiIRQHandler();
}

/**
  * @brief  TIM7 更新中断：1ms 系统心跳。
  *         给运动状态机算超时、给屏幕刷新限速用，处理函数在 SYSTEM/tick/tick.c 里。
  */
void TIM7_IRQHandler(void)
{
    Tick_IRQHandler();
}

/* IMU software UART bit timer (TIM6). */
void TIM6_DAC_IRQHandler(void)
{
    IMU_SoftUart_TimerIRQHandler();
}

/**
  * @brief  USART3 全局中断：串口3（PD8 = TX / PD9 = RX）接收。
  *         真正干活的在 HARDWARE/USART/usart3.c 的 USART3_RxIRQHandler()，
  *         这里就是个转发口，和上面 tick / 编码器的套路一样。
  */
void USART3_IRQHandler(void)
{
    USART3_RxIRQHandler();
}

/* X42S 反馈串口中断：收到字节后由 x42s.c 的环形缓冲取走 */
void USART2_IRQHandler(void)
{
#if (STEPPER_DEMO_ENABLE != 0)
    /* Old X42S axis-1 feedback (only used by the stepper demo). */
    X42S_USART2_IRQHandler();
#else
    /* USART2 is free; used by the radar link. */
    RadarUartPort_IRQHandler();
#endif
}

void UART4_IRQHandler(void)
{
    X42S_UART4_IRQHandler();
}

/**
  * @brief  UART5 全局中断：二维码扫描模块（PC12 = TX / PD2 = RX）。
  *         真正干活的在 HARDWARE/USART/uart5.c 的 UART5_RxIRQHandler()，
  *         这里就是个转发口，和 tick / 编码器的套路一样。
  */
void UART5_IRQHandler(void)
{
    UART5_RxIRQHandler();
}

void USART6_IRQHandler(void)
{
    WheelX_IRQHandler();
}

/**
  * @brief  USART1 全局中断：串口屏（PA9 = TX 发给屏 / PA10 = RX 收屏的触摸/按键事件）。
  *         这个口【收和发共用一根中断线】，所以进来先收数据、再发下一个字节，
  *         真正干活的在 HARDWARE/USART/usart1.c 的 USART1_IRQWork()，
  *         这里就是个转发口，和上面 tick / 编码器的套路一样。
  *         发的那半是 TXE：一条指令三十几个字节，9600 下要 30 多毫秒，
  *         全靠它在后台一个字节一个字节地发，主循环一点都不用等。
  *         注意：SYSTEM/usart/usart.h 里的 EN_USART1_RX 已经改成 0，
  *         那边那个同名的中断处理没编进来，两个不会撞车（撞了链接会报重复定义）。
  */
void USART1_IRQHandler(void)
{
    USART1_IRQWork();
}


/**
  * @}
  */


/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
