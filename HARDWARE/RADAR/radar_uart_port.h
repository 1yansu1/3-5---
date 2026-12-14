#ifndef RADAR_UART_PORT_H
#define RADAR_UART_PORT_H

#include "sys.h"
#include "app_config.h"
#include <stdbool.h>
#include <stdint.h>

#if (STEPPER_DEMO_ENABLE != 0)
#error "Radar uses USART2; set STEPPER_DEMO_ENABLE to 0 or move the radar to another UART"
#endif

/*
 * Radar link: USART2, PD5=TX / PD6=RX, 115200 8N1.
 *
 * PD5/PD6 are only used by the old X42S axis-1 feedback code. That code is
 * disabled while STEPPER_DEMO_ENABLE == 0 (X42S_Init is never called), so
 * USART2 is free for the radar.
 *
 * The radar TX pin is open-drain: add an external 4.7k pull-up from PD6
 * (USART2_RX) to 3.3V. Do not pull it up to 5V.
 */

void RadarUartPort_Init(void);

bool RadarUartPort_StartReceive(uint8_t *buffer, uint16_t length);
bool RadarUartPort_ReceiveIsActive(void);
uint16_t RadarUartPort_GetReceivePosition(uint16_t buffer_length);
bool RadarUartPort_StartTransmit(uint8_t *data, uint16_t length);
void RadarUartPort_AbortTransmit(void);
uint32_t RadarUartPort_GetTick(void);
uint32_t RadarUartPort_EnterCritical(void);
void RadarUartPort_ExitCritical(uint32_t previous_primask);

/* Called from USART2_IRQHandler(). */
void RadarUartPort_IRQHandler(void);

#endif
