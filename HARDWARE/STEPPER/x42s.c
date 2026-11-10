#include "x42s.h"
#include "delay.h"

/*
 * X42S 串口协议（自由协议，校验固定 0x6B）：
 *
 *   读位置误差：  [ID] 37 6B
 *   返回：        [ID] 37 符号 误差4字节 6B
 *   符号：        00 = 正，01 = 负
 *
 *   读实时位置：  [ID] 36 6B
 *   返回：        [ID] 36 符号 位置4字节 6B
 *
 *   读状态：      [ID] 3A 6B
 *   返回：        [ID] 3A 状态 6B
 *
 * 数据按大端解释：高字节在前。
 * 屏幕当前是 Emm 固件（角度 / err / clk），所以 0x37 和 0x36 的角度公式是
 *   angle = raw * 360 / 65536
 * 如果以后切到 X 固件，把 X42S_EMM_FIRMWARE 改成 0，公式变为 raw / 100。
 */

#define X42S_EMM_FIRMWARE       1

#define X42S_M1_ID              1U      /* 两路独立串口，两台都可以保持 ID=1 */
#define X42S_M2_ID              1U      /* 以后并成一条总线时，这里改成 2，电机也改成 2 */

#define X42S_BAUD               115200U
#define X42S_BUF_SIZE           64U
#define X42S_BUF_MASK           (X42S_BUF_SIZE - 1U)
#define X42S_TIMEOUT_MS         50U
#define X42S_CHECKSUM           0x6BU

#define X42S_FUNC_READ_POS      0x36U
#define X42S_FUNC_READ_ERR      0x37U
#define X42S_FUNC_READ_STATUS   0x3AU

typedef struct
{
    USART_TypeDef *uart;
    u8  id;
    volatile u8  buf[X42S_BUF_SIZE];
    volatile u16 head;
    volatile u16 tail;
    volatile u16 ovf;
} X42SPort_t;

static X42SPort_t s_port[2] =
{
    { USART2, X42S_M1_ID, { 0U }, 0U, 0U, 0U },
    { UART4,  X42S_M2_ID, { 0U }, 0U, 0U, 0U }
};

/*==============================================================================
 * 底层：GPIO / USART
 *============================================================================*/
static void X42S_GpioInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 | RCC_APB1Periph_UART4, ENABLE);

    /* PD5/PD6 = USART2_TX/RX，AF7 */
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource6, GPIO_AF_USART2);

    /* PC10/PC11 = UART4_TX/RX，AF8 */
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;

    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_Init(GPIOD, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_Init(GPIOC, &gpio);
}

static void X42S_UsartInit(USART_TypeDef *uart)
{
    USART_InitTypeDef init;

    USART_StructInit(&init);
    init.USART_BaudRate            = X42S_BAUD;
    init.USART_WordLength          = USART_WordLength_8b;
    init.USART_StopBits            = USART_StopBits_1;
    init.USART_Parity              = USART_Parity_No;
    init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    init.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(uart, &init);
    USART_Cmd(uart, ENABLE);
    USART_ITConfig(uart, USART_IT_RXNE, ENABLE);
}

static void X42S_NvicInit(void)
{
    NVIC_InitTypeDef nvic;

    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority        = 2U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;

    nvic.NVIC_IRQChannel = USART2_IRQn;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = UART4_IRQn;
    NVIC_Init(&nvic);
}

void X42S_Init(void)
{
    u32 i;

    X42S_GpioInit();
    X42S_UsartInit(USART2);
    X42S_UsartInit(UART4);
    X42S_NvicInit();

    for (i = 0U; i < 2U; i++)
    {
        s_port[i].head = 0U;
        s_port[i].tail = 0U;
        s_port[i].ovf  = 0U;
    }
}

/*==============================================================================
 * 环形缓冲：中断收，主循环取
 *============================================================================*/
static void X42S_Flush(X42SPort_t *p)
{
    p->tail = p->head;
}

static s16 X42S_ReadByte(X42SPort_t *p)
{
    u8 b;

    if (p->tail == p->head)
    {
        return -1;
    }

    b = p->buf[p->tail];
    p->tail = (u16)((p->tail + 1U) & X42S_BUF_MASK);
    return (s16)b;
}

static void X42S_SendByte(X42SPort_t *p, u8 b)
{
    while (USART_GetFlagStatus(p->uart, USART_FLAG_TXE) == RESET)
    {
    }

    USART_SendData(p->uart, (u16)b);
}

static void X42S_SendCommand(X42SPort_t *p, u8 func)
{
    X42S_SendByte(p, p->id);
    X42S_SendByte(p, func);
    X42S_SendByte(p, X42S_CHECKSUM);
}

static void X42S_SendCommand2(X42SPort_t *p, u8 func, u8 aux)
{
    X42S_SendByte(p, p->id);
    X42S_SendByte(p, func);
    X42S_SendByte(p, aux);
    X42S_SendByte(p, X42S_CHECKSUM);
}

static void X42S_RxIRQ(X42SPort_t *p)
{
    u8  b;
    u16 next;

    if (USART_GetFlagStatus(p->uart, USART_FLAG_RXNE) != RESET)
    {
        b = (u8)USART_ReceiveData(p->uart);
        next = (u16)((p->head + 1U) & X42S_BUF_MASK);

        if (next != p->tail)
        {
            p->buf[p->head] = b;
            p->head = next;
        }
        else
        {
            p->ovf++;
        }
    }

    if (USART_GetFlagStatus(p->uart, USART_FLAG_ORE) != RESET)
    {
        (void)p->uart->DR;
        p->ovf++;
    }
}

void X42S_USART2_IRQHandler(void)
{
    X42S_RxIRQ(&s_port[0]);
}

void X42S_UART4_IRQHandler(void)
{
    X42S_RxIRQ(&s_port[1]);
}

/*==============================================================================
 * 协议：发命令，等一帧
 *============================================================================*/
static u8 X42S_WaitFrame(X42SPort_t *p, u8 func, u8 *frame, u8 frame_len)
{
    u8  idx = 0U;
    u8  b;
    u32 waited = 0U;
    s16 rb;

    while (waited < X42S_TIMEOUT_MS)
    {
        while ((rb = X42S_ReadByte(p)) >= 0)
        {
            b = (u8)rb;

            if (idx == 0U)
            {
                if (b == p->id)
                {
                    frame[0] = b;
                    idx = 1U;
                }
            }
            else if (idx == 1U)
            {
                if (b == func)
                {
                    frame[1] = b;
                    idx = 2U;
                }
                else if (b == p->id)
                {
                    frame[0] = b;
                    idx = 1U;
                }
                else
                {
                    idx = 0U;
                }
            }
            else
            {
                frame[idx] = b;
                idx++;

                if (idx >= frame_len)
                {
                    if (frame[frame_len - 1U] == X42S_CHECKSUM)
                    {
                        return X42S_OK;
                    }
                    idx = 0U;
                }
            }
        }

        delay_ms(1);
        waited++;
    }

    return X42S_TIMEOUT;
}

static u8 X42S_Command(u8 motor, u8 func, u8 *frame, u8 frame_len)
{
    X42SPort_t *p;

    if (motor > 1U)
    {
        return X42S_ERROR;
    }

    p = &s_port[motor];
    X42S_Flush(p);
    X42S_SendCommand(p, func);

    return X42S_WaitFrame(p, func, frame, frame_len);
}

static u8 X42S_Command2(u8 motor, u8 func, u8 aux, u8 *frame, u8 frame_len)
{
    X42SPort_t *p;

    if (motor > 1U)
    {
        return X42S_ERROR;
    }

    p = &s_port[motor];
    X42S_Flush(p);
    X42S_SendCommand2(p, func, aux);

    return X42S_WaitFrame(p, func, frame, frame_len);
}

/*==============================================================================
 * 对外：读误差 / 位置 / 状态
 *============================================================================*/
u8 X42S_ReadError(u8 motor, float *err_deg)
{
    u8  frame[8];
    u32 raw;
    float val;

    if (err_deg == 0)
    {
        return X42S_ERROR;
    }

    if (X42S_Command(motor, X42S_FUNC_READ_ERR, frame, 8U) != X42S_OK)
    {
        return X42S_ERROR;
    }

    raw = ((u32)frame[3] << 24) | ((u32)frame[4] << 16) |
          ((u32)frame[5] << 8)  |  (u32)frame[6];

#if X42S_EMM_FIRMWARE
    val = ((float)raw * 360.0f) / 65536.0f;
#else
    val = (float)raw / 100.0f;
#endif

    if (frame[2] == 0x01U)
    {
        val = -val;
    }

    *err_deg = val;
    return X42S_OK;
}

u8 X42S_ReadPosition(u8 motor, float *pos_deg)
{
    u8  frame[8];
    u32 raw;
    float val;

    if (pos_deg == 0)
    {
        return X42S_ERROR;
    }

    if (X42S_Command(motor, X42S_FUNC_READ_POS, frame, 8U) != X42S_OK)
    {
        return X42S_ERROR;
    }

    raw = ((u32)frame[3] << 24) | ((u32)frame[4] << 16) |
          ((u32)frame[5] << 8)  |  (u32)frame[6];

#if X42S_EMM_FIRMWARE
    val = ((float)raw * 360.0f) / 65536.0f;
#else
    val = (float)raw / 100.0f;
#endif

    if (frame[2] == 0x01U)
    {
        val = -val;
    }

    *pos_deg = val;
    return X42S_OK;
}

u8 X42S_ReadStatus(u8 motor, u8 *status)
{
    u8 frame[4];

    if (status == 0)
    {
        return X42S_ERROR;
    }

    if (X42S_Command(motor, X42S_FUNC_READ_STATUS, frame, 4U) != X42S_OK)
    {
        return X42S_ERROR;
    }

    *status = frame[2];
    return X42S_OK;
}

/* 解除堵转/过热/过流保护：返回 02 表示成功，E2 表示当前没有这些保护 */
u8 X42S_ClearStall(u8 motor)
{
    u8 frame[4];

    if (X42S_Command2(motor, 0x0EU, 0x52U, frame, 4U) != X42S_OK)
    {
        return X42S_ERROR;
    }

    if (frame[2] == 0x02U)
    {
        return X42S_OK;
    }

    return X42S_ERROR;
}
