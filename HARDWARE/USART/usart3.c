#include "usart3.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 工程 串口3(USART3)接收驱动
//
// 实现就三句话：
//   1) USART3_Init 把 PD8 / PD9 配成 AF7 复用，串口配好，打开 RXNE 中断，挂 NVIC；
//   2) USART3_RxIRQHandler 每收到一个字节，就往环形缓冲区的 head 处塞一格；
//   3) 主循环从 tail 处取 —— 一头塞一头取，两边各动各的指针。
//      所以取数据的时候不用关中断，也不存在"取到一半被中断撕开"的问题。
//
// 环形缓冲区怎么回绕：
//   head 和 tail 都在 0 ~ BUF_SIZE-1 之间转圈，别去管谁大谁小，
//   没读走的字节数就是 (head - tail) & (BUF_SIZE-1)。
//   u16 减法自己会溢出回绕，刚好就是我们要的效果，所以全篇一个 & 掩码搞定。
//   BUF_SIZE 必须是 2 的幂才能这么写，改大小记得保持（64 / 128 / 256 / 512...）。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 内部变量 =========================*/
/* 环形缓冲区。s_rx_head 只有中断改，s_rx_tail 只有主循环改，两边互不干扰 */
static u8  s_rx_buf[USART3_RX_BUF_SIZE];
static volatile u16 s_rx_head = 0U;     /* 中断写：下一个放字节的位置 */
static volatile u16 s_rx_tail = 0U;     /* 主循环读：下一个取字节的位置 */
static volatile u16 s_rx_ovf  = 0U;     /* 丢字节计数（缓冲区满 / 硬件溢出） */

#define USART3_BUF_MASK     (USART3_RX_BUF_SIZE - 1U)

/*========================= 初始化 =========================*/
void USART3_Init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 时钟：PD8/PD9 在 GPIOD，USART3 挂在 APB1 上 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PD8 -> USART3_TX，PD9 -> USART3_RX。F4 上这俩脚的复用功能号是 AF7 */
    GPIO_PinAFConfig(GPIOD, USART3_TX_PIN_SRC, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOD, USART3_RX_PIN_SRC, GPIO_AF_USART3);

    GPIO_InitStructure.GPIO_Pin   = USART3_TX_RX_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;       /* 复用功能 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;       /* RX 上拉：线没插的时候别悬空乱收 */
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* 串口本体：8 位数据、1 位停止、无校验、无流控，收发都开 */
    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);

    USART_Cmd(USART3, ENABLE);

    /* 只开 RXNE（收到一个字节）这一个中断源。
       故意没开错误中断（CR3 的 EIE）：硬件溢出 ORE 在中断里收字节的时候
       顺手就清掉了，见下面 RX 中断里的说明 */
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = USART3_IRQ_PREEMPT;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = USART3_IRQ_SUB;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART3_Reset();     /* 缓冲区清干净，重复初始化时不留上次的半行数据 */
}

/*========================= 中断：收一个字节 =========================*/
void USART3_RxIRQHandler(void)
{
    u8  res;
    u16 next;

    /* 有字节到了。USART_GetFlagStatus 会先读一次 SR，紧接着下面读 DR，
       这一对读下来，ORE（硬件溢出）也一起清掉了 —— 就是老资料里说的
       "读 SR 再读 DR"。少读一个，ORE 就一直挂着，后面一个字节都收不进来 */
    if (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) != RESET)
    {
        res = (u8)USART_ReceiveData(USART3);

        next = (u16)((s_rx_head + 1U) & USART3_BUF_MASK);

        if (next != s_rx_tail)      /* 下一格不是尾巴，说明还有空位 */
        {
            s_rx_buf[s_rx_head] = res;
            s_rx_head = next;
        }
        else                        /* 满了：这一字节只能丢掉，计数 +1 */
        {
            s_rx_ovf++;
        }
    }

    /* 万一只剩下 ORE 挂着（硬件真丢过字节），也得读一下 DR 把它清掉 */
    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET)
    {
        (void)USART3->DR;
        s_rx_ovf++;
    }
}

/*========================= 取数据：主循环这边 =========================*/
u16 USART3_Available(void)
{
    u16 head = s_rx_head;       /* 先各抓一次快照：中断随时在改 head */
    u16 tail = s_rx_tail;

    return (u16)((head - tail) & USART3_BUF_MASK);
}

s16 USART3_ReadByte(void)
{
    s16 b = -1;

    if (s_rx_tail != s_rx_head)
    {
        b = (s16)s_rx_buf[s_rx_tail];
        s_rx_tail = (u16)((s_rx_tail + 1U) & USART3_BUF_MASK);
    }

    return b;
}

u16 USART3_Read(u8 *buf, u16 len)
{
    u16 n = 0U;

    if ((buf == 0) || (len == 0U))
    {
        return 0U;
    }

    while ((n < len) && (s_rx_tail != s_rx_head))
    {
        buf[n] = s_rx_buf[s_rx_tail];
        s_rx_tail = (u16)((s_rx_tail + 1U) & USART3_BUF_MASK);
        n++;
    }

    return n;
}

int USART3_GetLine(char *line, int max_len)
{
    u16 n;              /* 缓冲区里现在一共有多少字节 */
    u16 i;              /* 从 tail 数到 '\n' 走了几格 */
    u16 tail;
    u8  c;
    int len = 0;        /* 这一行已经攒了几个字符 */

    if ((line == 0) || (max_len <= 1))
    {
        return -1;
    }

    n = USART3_Available();

    /* 从头往尾数，看有没有 '\n'；没有就说明一行还没收完，缓冲区原样不动 */
    for (i = 0U; i < n; i++)
    {
        if (s_rx_buf[(u16)((s_rx_tail + i) & USART3_BUF_MASK)] == (u8)'\n')
        {
            break;
        }
    }
    if (i >= n)
    {
        return -1;
    }

    /* 有整行了：从 tail 一字节一字节搬进 line，'\r' 丢掉，碰到 '\n' 停。
       tail 到 '\n' 这一段都在 head 后面，中断不会来碰，放心搬 */
    tail = s_rx_tail;
    for (;;)
    {
        c = s_rx_buf[tail];

        if (c == (u8)'\n')
        {
            break;
        }
        if ((c != (u8)'\r') && (len < (max_len - 1)))
        {
            line[len] = (char)c;
            len++;
        }

        tail = (u16)((tail + 1U) & USART3_BUF_MASK);
    }
    s_rx_tail = (u16)((tail + 1U) & USART3_BUF_MASK);   /* 连 '\n' 一起吃掉 */
    line[len] = '\0';

    return len;
}

void USART3_Reset(void)
{
    s_rx_tail = s_rx_head;      /* 尾巴追上头 = 没数据了。中断那边不受影响 */
}

u16 USART3_OverflowCount(void)
{
    return s_rx_ovf;
}

/*========================= 发数据：回显 / 回个 OK 用 =========================*/
void USART3_SendByte(u8 b)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);   /* 等发送寄存器空出来 */

    USART_SendData(USART3, b);
}

void USART3_SendBuf(const u8 *buf, u16 len)
{
    u16 i;

    for (i = 0U; i < len; i++)
    {
        USART3_SendByte(buf[i]);
    }
}

void USART3_SendString(const char *str)
{
    while (*str != '\0')
    {
        USART3_SendByte((u8)(*str));
        str++;
    }
}
