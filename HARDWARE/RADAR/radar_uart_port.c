#include "radar_uart_port.h"
#include "radar_client.h"
#include "tick.h"

/* USART2 on PD5/PD6. Keep the radar protocol at 115200 8N1. */
#define RADAR_USART                 USART2
#define RADAR_USART_CLK             RCC_APB1Periph_USART2
#define RADAR_GPIO_CLK              RCC_AHB1Periph_GPIOD
#define RADAR_GPIO_PORT             GPIOD
#define RADAR_TX_PIN                GPIO_Pin_5
#define RADAR_RX_PIN                GPIO_Pin_6
#define RADAR_TX_PINSRC             GPIO_PinSource5
#define RADAR_RX_PINSRC             GPIO_PinSource6
#define RADAR_GPIO_AF               GPIO_AF_USART2
#define RADAR_BAUDRATE              115200U

/* The client owns this memory (rx_dma[512]); the ISR writes into it. */
static uint8_t * volatile s_rx_buf = 0;
static volatile uint16_t s_rx_len = 0U;
static volatile uint16_t s_rx_pos = 0U;
static volatile uint8_t  s_rx_active = 0U;

void RadarUartPort_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RADAR_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(RADAR_USART_CLK, ENABLE);

    GPIO_PinAFConfig(RADAR_GPIO_PORT, RADAR_TX_PINSRC, RADAR_GPIO_AF);
    GPIO_PinAFConfig(RADAR_GPIO_PORT, RADAR_RX_PINSRC, RADAR_GPIO_AF);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = RADAR_TX_PIN | RADAR_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;      /* radar TX is open-drain */
    GPIO_Init(RADAR_GPIO_PORT, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate            = RADAR_BAUDRATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(RADAR_USART, &usart);

    USART_ITConfig(RADAR_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(RADAR_USART, ENABLE);

    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

bool RadarUartPort_StartReceive(uint8_t *buffer, uint16_t length)
{
    if ((buffer == 0) || (length == 0U))
    {
        return false;
    }

    s_rx_active = 0U;
    USART_ITConfig(RADAR_USART, USART_IT_RXNE, DISABLE);

    s_rx_buf = buffer;
    s_rx_len = length;
    s_rx_pos = 0U;

    /* Reading SR then DR clears PE/FE/NE/ORE. */
    (void)RADAR_USART->SR;
    (void)RADAR_USART->DR;

    USART_ITConfig(RADAR_USART, USART_IT_RXNE, ENABLE);
    s_rx_active = 1U;
    return true;
}

bool RadarUartPort_ReceiveIsActive(void)
{
    return (s_rx_active != 0U) ? true : false;
}

uint16_t RadarUartPort_GetReceivePosition(uint16_t buffer_length)
{
    if (buffer_length == 0U)
    {
        return 0U;
    }
    return (uint16_t)(s_rx_pos % buffer_length);
}

bool RadarUartPort_StartTransmit(uint8_t *data, uint16_t length)
{
    uint16_t i;
    uint32_t guard;

    if ((data == 0) || (length == 0U))
    {
        return false;
    }

    /* Initial bring-up uses a short blocking TX. Radar commands are small
       (HELLO/heartbeat ~8 bytes, scan commands ~10 bytes), so this only
       costs well under 1 ms at 115200. */
    USART_ClearFlag(RADAR_USART, USART_FLAG_TC);

    for (i = 0U; i < length; i++)
    {
        guard = 0U;
        while (USART_GetFlagStatus(RADAR_USART, USART_FLAG_TXE) == RESET)
        {
            guard++;
            if (guard > 200000U)
            {
                return false;
            }
        }
        USART_SendData(RADAR_USART, data[i]);
    }

    guard = 0U;
    while (USART_GetFlagStatus(RADAR_USART, USART_FLAG_TC) == RESET)
    {
        guard++;
        if (guard > 200000U)
        {
            return false;
        }
    }

    RadarClient_OnUartTxCompleteInterrupt();
    return true;
}

void RadarUartPort_AbortTransmit(void)
{
    /* Blocking TX has already finished when this is called by the client. */
}

uint32_t RadarUartPort_GetTick(void)
{
    return Tick_Get();
}

uint32_t RadarUartPort_EnterCritical(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}

void RadarUartPort_ExitCritical(uint32_t previous_primask)
{
    if (previous_primask == 0U)
    {
        __enable_irq();
    }
}

void RadarUartPort_IRQHandler(void)
{
    uint16_t sr = RADAR_USART->SR;

    if ((sr & USART_FLAG_RXNE) != 0U)
    {
        uint8_t b = (uint8_t)RADAR_USART->DR;

        if ((s_rx_active != 0U) && (s_rx_buf != 0) && (s_rx_len != 0U))
        {
            s_rx_buf[s_rx_pos] = b;
            s_rx_pos++;
            if (s_rx_pos >= s_rx_len)
            {
                s_rx_pos = 0U;
            }
        }
    }

    if ((sr & (USART_FLAG_ORE | USART_FLAG_FE |
               USART_FLAG_NE | USART_FLAG_PE)) != 0U)
    {
        volatile uint16_t tmp;
        tmp = RADAR_USART->SR;
        tmp = RADAR_USART->DR;
        (void)tmp;

        RadarClient_OnUartErrorInterrupt(1U);
    }
}
