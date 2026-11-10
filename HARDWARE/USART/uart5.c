#include "uart5.h"
#include "delay.h"
#include "tick.h"

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 工程 UART5 接收驱动 —— 二维码扫描模块（QL3301L）
//
//   PC12 = UART5_TX  -> 模块 PIN4 UART_RXD
//   PD2  = UART5_RX  <- 模块 PIN5 UART_TXD
//
// 实现和 usart3.c 一个套路：
//   1) UART5_Init 把 PC12/PD2 配成 AF8，串口 8N1，开 RXNE 中断，挂 NVIC；
//   2) 中断每收到一个字节，往环形缓冲区 head 处塞一格；
//   3) 主循环从 tail 处取。一头塞一头取，取数据时不用关中断。
//
// 这两个脚原来是 SDIO 的 CK/CMD（板上 MiniSD 卡座）。SD 卡在本工程里已经不用，
// 接线时卡座空着，不要插卡。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 内部变量 =========================*/
static u8  s_rx_buf[UART5_RX_BUF_SIZE];
static volatile u16 s_rx_head = 0U;     /* 中断写：下一个放字节的位置 */
static volatile u16 s_rx_tail = 0U;     /* 主循环读：下一个取字节的位置 */
static volatile u16 s_rx_ovf  = 0U;     /* 丢字节计数（缓冲区满 / 硬件溢出） */

#define UART5_BUF_MASK      (UART5_RX_BUF_SIZE - 1U)

/*========================= 初始化 =========================*/
void UART5_Init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 时钟：PC12 在 GPIOC，PD2 在 GPIOD；UART5 挂在 APB1 上 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);

    /* PC12 -> UART5_TX，PD2 -> UART5_RX。F4 上这两个脚的复用功能号是 AF8 */
    GPIO_PinAFConfig(GPIOC, UART5_TX_PIN_SRC, GPIO_AF_UART5);
    GPIO_PinAFConfig(GPIOD, UART5_RX_PIN_SRC, GPIO_AF_UART5);

    /* TX：PC12，推挽复用；上拉不影响 */
    GPIO_InitStructure.GPIO_Pin   = UART5_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* RX：PD2，复用输入；上拉，线没插的时候别悬空乱收 */
    GPIO_InitStructure.GPIO_Pin   = UART5_RX_PIN;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* 串口本体：8 位数据、1 位停止、无校验、无流控，收发都开 */
    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART5, &USART_InitStructure);

    USART_Cmd(UART5, ENABLE);

    /* 只开 RXNE；ORE 在中断里读 SR/DR 的时候一起清掉 */
    USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = UART5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART5_IRQ_PREEMPT;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = UART5_IRQ_SUB;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    UART5_Reset();
}

/*========================= 中断：收一个字节 =========================*/
void UART5_RxIRQHandler(void)
{
    u8  res;
    u16 next;

    if (USART_GetFlagStatus(UART5, USART_FLAG_RXNE) != RESET)
    {
        res = (u8)USART_ReceiveData(UART5);

        next = (u16)((s_rx_head + 1U) & UART5_BUF_MASK);

        if (next != s_rx_tail)
        {
            s_rx_buf[s_rx_head] = res;
            s_rx_head = next;
        }
        else
        {
            s_rx_ovf++;
        }
    }

    /* 硬件溢出：读 SR 再读 DR 清 ORE */
    if (USART_GetFlagStatus(UART5, USART_FLAG_ORE) != RESET)
    {
        (void)UART5->DR;
        s_rx_ovf++;
    }
}

/*========================= 取数据：主循环这边 =========================*/
u16 UART5_Available(void)
{
    u16 head = s_rx_head;
    u16 tail = s_rx_tail;

    return (u16)((head - tail) & UART5_BUF_MASK);
}

s16 UART5_ReadByte(void)
{
    s16 b = -1;

    if (s_rx_tail != s_rx_head)
    {
        b = (s16)s_rx_buf[s_rx_tail];
        s_rx_tail = (u16)((s_rx_tail + 1U) & UART5_BUF_MASK);
    }

    return b;
}

u16 UART5_Read(u8 *buf, u16 len)
{
    u16 n = 0U;

    if ((buf == 0) || (len == 0U))
    {
        return 0U;
    }

    while ((n < len) && (s_rx_tail != s_rx_head))
    {
        buf[n] = s_rx_buf[s_rx_tail];
        s_rx_tail = (u16)((s_rx_tail + 1U) & UART5_BUF_MASK);
        n++;
    }

    return n;
}

int UART5_GetLine(char *line, int max_len)
{
    u16 n;
    u16 i;
    u16 tail;
    u8  c;
    int len = 0;

    if ((line == 0) || (max_len <= 1))
    {
        return -1;
    }

    n = UART5_Available();

    /* 先找结束符：'\r'、'\n'、'\t' 都认（QL3301L 的结束符可配 CR / CRLF / TAB） */
    for (i = 0U; i < n; i++)
    {
        c = s_rx_buf[(u16)((s_rx_tail + i) & UART5_BUF_MASK)];
        if ((c == (u8)'\r') || (c == (u8)'\n') || (c == (u8)'\t'))
        {
            break;
        }
    }
    if (i >= n)
    {
        return -1;
    }

    /* 有整行了：搬进 line，结束符不搬 */
    tail = s_rx_tail;
    for (;;)
    {
        c = s_rx_buf[tail];

        if ((c == (u8)'\r') || (c == (u8)'\n') || (c == (u8)'\t'))
        {
            break;
        }
        if (len < (max_len - 1))
        {
            line[len] = (char)c;
            len++;
        }

        tail = (u16)((tail + 1U) & UART5_BUF_MASK);
    }

    /* 连结束符一起吃掉；如果是 CRLF，把后面的 LF 也吃掉 */
    s_rx_tail = (u16)((tail + 1U) & UART5_BUF_MASK);
    if ((c == (u8)'\r') && (s_rx_tail != s_rx_head) &&
        (s_rx_buf[s_rx_tail] == (u8)'\n'))
    {
        s_rx_tail = (u16)((s_rx_tail + 1U) & UART5_BUF_MASK);
    }

    line[len] = '\0';

    return len;
}

/* 看一眼缓冲区开头 len 个字节，但不取走。返回 1 = 够 len 个，0 = 不够 */
static u8 UART5_Peek(u8 *buf, u16 len)
{
    u16 head = s_rx_head;
    u16 tail = s_rx_tail;
    u16 n = (u16)((head - tail) & UART5_BUF_MASK);
    u16 i;

    if ((buf == 0) || (n < len))
    {
        return 0U;
    }

    for (i = 0U; i < len; i++)
    {
        buf[i] = s_rx_buf[(u16)((tail + i) & UART5_BUF_MASK)];
    }
    return 1U;
}

/* 从缓冲区开头丢掉 len 个字节 */
static void UART5_Discard(u16 len)
{
    while ((len > 0U) && (s_rx_tail != s_rx_head))
    {
        s_rx_tail = (u16)((s_rx_tail + 1U) & UART5_BUF_MASK);
        len--;
    }
}

/* 只保留能显示的 ASCII 字符，去掉协议头/前缀里的不可见字节。
   返回清理后的长度。 */
static int QR_CleanLine(char *line, int len)
{
    int i;
    int k = 0;

    for (i = 0; i < len; i++)
    {
        u8 c = (u8)line[i];

        if ((c >= 0x20U) && (c <= 0x7EU))
        {
            line[k] = line[i];
            k++;
        }
    }

    line[k] = '\0';
    return k;
}

int QR_GetLine(char *line, int max_len)
{
    static u16 s_last_head = 0U;
    static u32 s_last_tick = 0U;
    u8  hdr[4];
    u16 head;
    u16 n;
    int len;

    if ((line == 0) || (max_len <= 1))
    {
        return -1;
    }

    for (;;)
    {
        /* 命令应答：02 00 00 01 <data> <CRC_H> <CRC_L>，一共 7 字节 */
        if ((UART5_Available() >= 4U) && (UART5_Peek(hdr, 4U) != 0U) &&
            (hdr[0] == 0x02U) && (hdr[1] == 0x00U) &&
            (hdr[2] == 0x00U) && (hdr[3] == 0x01U))
        {
            if (UART5_Available() < 7U)
            {
                return -1;          /* 应答还没收全，等下一次 */
            }
            UART5_Discard(7U);
            continue;
        }

        /* 有 CR/LF/TAB 就按结束符切一行 */
        len = UART5_GetLine(line, max_len);
        if (len >= 0)
        {
            len = QR_CleanLine(line, len);
            if (len > 0)
            {
                s_last_head = s_rx_head;
                s_last_tick = Tick_Get();
                return len;
            }
            continue;               /* 只有协议头/结束符，丢掉继续找 */
        }

        /* 结束符被关掉时（0x0060 bit0=0 或类型=11），
           靠“空闲 QR_LINE_IDLE_MS 毫秒”断帧。 */
        head = s_rx_head;
        if (head != s_last_head)
        {
            s_last_head = head;
            s_last_tick = Tick_Get();
        }

        n = UART5_Available();
        if (n == 0U)
        {
            return -1;
        }
        if (Tick_Elapsed(s_last_tick) < QR_LINE_IDLE_MS)
        {
            return -1;
        }

        /* 半截命令应答：丢掉，别当扫码数据 */
        if ((UART5_Peek(hdr, 1U) != 0U) && (hdr[0] == 0x02U))
        {
            UART5_Discard(n);
            return -1;
        }

        len = 0;
        while ((n > 0U) && (len < (max_len - 1)))
        {
            u8 c = s_rx_buf[s_rx_tail];

            s_rx_tail = (u16)((s_rx_tail + 1U) & UART5_BUF_MASK);
            n--;

            if ((c >= 0x20U) && (c <= 0x7EU))
            {
                line[len] = (char)c;
                len++;
            }
        }
        UART5_Discard(n);           /* max_len 装不下的也丢掉 */
        line[len] = '\0';
        s_last_head = s_rx_head;
        s_last_tick = Tick_Get();
        return (len > 0) ? len : -1;
    }
}

void UART5_Reset(void)
{
    s_rx_tail = s_rx_head;
}

u16 UART5_OverflowCount(void)
{
    return s_rx_ovf;
}

/*========================= 发数据 =========================*/
void UART5_SendByte(u8 b)
{
    while (USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET);

    USART_SendData(UART5, b);
}

void UART5_SendBuf(const u8 *buf, u16 len)
{
    u16 i;

    for (i = 0U; i < len; i++)
    {
        UART5_SendByte(buf[i]);
    }
}

void UART5_SendString(const char *str)
{
    while (*str != '\0')
    {
        UART5_SendByte((u8)(*str));
        str++;
    }
}

/*========================= QL3301L 模式控制 =========================*/
/* 0x0000 的高 6 位（LED/静音/灯）。上电自动读一次，切模式时按它来 */
static u8 s_mode_base = (QR_MODE_BASE & 0xFCU);

/* 等一个 7 字节命令应答：02 00 00 01 <data> <CRC_H> <CRC_L>。
   成功返回 1，*data 是应答里的数据字节；超时返回 0。 */
static u8 QR_WaitResponse(u8 *data, u16 timeout_ms)
{
    u8  buf[24];
    u16 n;
    u16 i;
    u16 waited = 0U;

    while (waited < timeout_ms)
    {
        delay_ms(5U);
        waited = (u16)(waited + 5U);

        n = UART5_Available();
        if (n < 7U)
        {
            continue;
        }
        if (n > (u16)sizeof(buf))
        {
            n = (u16)sizeof(buf);
        }
        n = UART5_Read(buf, n);

        for (i = 0U; (u16)(i + 6U) < n; i++)
        {
            if ((buf[i] == 0x02U) && (buf[i + 1U] == 0x00U) &&
                (buf[i + 2U] == 0x00U) && (buf[i + 3U] == 0x01U))
            {
                if (data != 0)
                {
                    *data = buf[i + 4U];
                }
                return 1U;
            }
        }
    }

    return 0U;
}

/* 读一个标志位：7E 00 07 01 00 <addr> 01 AB CD（AB CD = 免 CRC） */
static u8 QR_ReadReg(u8 addr, u8 *out)
{
    u8 cmd[9];
    u8 ok;

    cmd[0] = 0x7EU;
    cmd[1] = 0x00U;
    cmd[2] = 0x07U;
    cmd[3] = 0x01U;
    cmd[4] = 0x00U;
    cmd[5] = addr;
    cmd[6] = 0x01U;
    cmd[7] = 0xABU;
    cmd[8] = 0xCDU;

    UART5_Reset();
    UART5_SendBuf(cmd, 9U);
    ok = QR_WaitResponse(out, 120U);
    UART5_Reset();
    return ok;
}

/* 写一个标志位：7E 00 08 01 00 <addr> <data> AB CD（AB CD = 免 CRC） */
static void QR_WriteRegWait(u8 addr, u8 data)
{
    u8 cmd[9];
    u8 dummy;

    cmd[0] = 0x7EU;
    cmd[1] = 0x00U;
    cmd[2] = 0x08U;
    cmd[3] = 0x01U;
    cmd[4] = 0x00U;
    cmd[5] = addr;
    cmd[6] = data;
    cmd[7] = 0xABU;
    cmd[8] = 0xCDU;

    UART5_Reset();
    UART5_SendBuf(cmd, 9U);
    (void)QR_WaitResponse(&dummy, 120U);
    UART5_Reset();
}

/* 上电自动识别波特率，并读回模块 0x0000 的高 6 位。
   读 0x0000 的命令：7E 00 07 01 00 00 01 AB CD
   正常应答：02 00 00 01 <data> <CRC_H> <CRC_L> */
u32 QR_InitAuto(void)
{
    static const u32 bauds[] = { 9600U, 115200U, 57600U, 38400U, 19200U, 14400U, 4800U, 2400U, 1200U };
    u8 val;
    u8 b;
    u8 bad;

    for (b = 0U; b < (u8)(sizeof(bauds) / sizeof(bauds[0])); b++)
    {
        UART5_Init(bauds[b]);
        if (QR_ReadReg(0x00U, &val) == 0U)
        {
            continue;
        }

        s_mode_base = (u8)(val & 0xFCU);

        /* 0x000D bits1-0：00=串口，01=USB-HID，10=串口&HID，11=USB 虚拟串口。
           出厂默认是 USB-HID，这时 TTL 的 PIN5 不会有扫码数据。
           只在 USB 独占时改成 10（HID & TTL），这样 USB 还能用，TTL 也有数据。 */
        if (QR_ReadReg(0x0DU, &val) != 0U)
        {
            if (((val & 0x03U) == 0x01U) || ((val & 0x03U) == 0x03U))
            {
                QR_WriteRegWait(0x0DU, (u8)((val & 0xFCU) | 0x02U));
            }
        }
        else
        {
            QR_WriteRegWait(0x0DU, 0x02U);
        }

        /* 0x0060：bit7=协议，bit3=前缀，bit2=Code ID，bit1=后缀，
           bits6-5=结束符类型，bit0=结束符开关。
           有协议/前后缀/Code ID/没结束符时，改成“原始数据 + CRLF”，
           屏上就只看到 341+231+451+123 这一行。 */
        if (QR_ReadReg(0x60U, &val) != 0U)
        {
            bad = 0U;
            if ((val & 0x80U) != 0U) { bad = 1U; }          /* 带协议 */
            if ((val & 0x08U) != 0U) { bad = 1U; }          /* 前缀 */
            if ((val & 0x04U) != 0U) { bad = 1U; }          /* Code ID */
            if ((val & 0x02U) != 0U) { bad = 1U; }          /* 后缀 */
            if ((val & 0x01U) == 0U) { bad = 1U; }          /* 结束符关 */
            if (((val >> 5) & 0x03U) == 0x03U) { bad = 1U; }/* 结束符=无 */

            if (bad != 0U)
            {
                QR_WriteRegWait(0x60U, 0x21U);
            }
        }
        else
        {
            QR_WriteRegWait(0x60U, 0x21U);
        }

        UART5_Reset();
        return bauds[b];
    }

    /* 没识别到：按默认 9600，高 6 位用编译默认值 */
    UART5_Init(9600U);
    s_mode_base = (QR_MODE_BASE & 0xFCU);
    return 0U;
}
/* 写标志位 0x0000：7E 00 08 01 00 00 <data> AB CD
   AB CD = 免 CRC（手册明确支持）。
   data 低 2 位是模式，高 6 位用上电读到的 s_mode_base（读不到时才用 QR_MODE_BASE）。 */
void QR_SetMode(QR_Mode_t mode)
{
    u8 cmd[9];

    cmd[0] = 0x7EU;
    cmd[1] = 0x00U;
    cmd[2] = 0x08U;     /* 写标志位 */
    cmd[3] = 0x01U;     /* 1 个数据字节 */
    cmd[4] = 0x00U;     /* 地址高字节 */
    cmd[5] = 0x00U;     /* 地址低字节：0x0000 */
    cmd[6] = (u8)((s_mode_base & 0xFCU) | ((u8)mode & 0x03U));
    cmd[7] = 0xABU;     /* 免 CRC */
    cmd[8] = 0xCDU;

    UART5_SendBuf(cmd, 9U);
}

/* 命令触发模式：往 0x0002 的 bit0 写 1，模块开始一次识读 */
void QR_TriggerOnce(void)
{
    static const u8 cmd[9] = { 0x7EU, 0x00U, 0x08U, 0x01U, 0x00U, 0x02U, 0x01U, 0xABU, 0xCDU };

    UART5_SendBuf(cmd, 9U);
}

/* 保存整个标志位列表到内部 Flash */
void QR_SaveConfig(void)
{
    static const u8 cmd[9] = { 0x7EU, 0x00U, 0x09U, 0x01U, 0x00U, 0x00U, 0x00U, 0xDEU, 0xC8U };

    UART5_SendBuf(cmd, 9U);
}
