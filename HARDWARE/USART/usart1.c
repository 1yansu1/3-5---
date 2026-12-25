#include "usart1.h"
#include "tick.h"       /* 静默切帧要看时间：Tick_Get() / Tick_Elapsed() */
#include <string.h>     /* strlen：算一条指令要占多少格 */

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 工程 串口1(USART1)驱动 —— 串口屏专用：PA9 发，PA10 收（触摸/按键）
//
//【收是怎么收的】
//   USART1_IRQWork() 每收到一个字节就往 s_build 里追加一格，顺便记时间。
//   "上一帧到现在超过 USART1_FRAME_GAP_MS 没有新字节进来"
//   —— 是的话，s_build 里那份就是一整帧，抄到 s_ready 里等主循环来取。
//
//   切帧为什么两条路都要判一次：
//     · 中断里判：给"发送方正一帧接一帧地发"用。第二个字节一进来就发现中间空得太久，
//       上一帧到这儿就算完了；不判的话两帧会被粘成一帧。
//     · USART1_GetFrame 里也判：给"发送方发完这一帧就歇了"用。光靠中断判不出这种
//       "后面再没有字节了"的情况，最后一帧会一直挂着取不出来。
//
//   【主循环被卡住也不会把两帧粘起来】主循环刷一次 OLED 要 60~100ms，那段时间里
//   可能来过好几帧。因为中断这边也在判时间，来的每一帧都会当场切好放进 s_ready
//   （后来的把前面的顶掉），主循环忙完了取到的永远是最新的一帧，不会拿到一坨。
//
//【发是怎么发的（重点在这）】
//   主循环调用 USART1_SendXxx() 只是把字节往 s_tx_buf 里排个队，排完就走，
//   一个字节都不等。真正的"往 DR 里塞字节"是 TXE 中断干的：队列里有货就一直进
//   中断发，发空了就把 TXE 中断关掉（不关的话 DR 一直是空的，中断会没完没了地进，
//   CPU 就废了）。所以主循环发一条 35 个字节的指令，花的是"搬 35 个字节"的时间
//   （几微秒），9600 下那 30 多毫秒的发送时间全在中断里、在后台慢慢过去。
//
//   【整条指令要么全发、要么一条都不发】发送缓冲区装不下就整条丢掉
//   （USART1_TxDropped() 计数），绝不发半条：陶晶驰屏靠末尾的 FF FF FF 认指令结束，
//   半条指令发过去，屏会一直卡在"等这条指令剩下的部分"，那个控件就再也不更新了。
//
//【收和发挤在一个串口上会不会打架】不会。UART 的收（RXNE 中断）和发（TXE 中断）
//   是两套独立的中断源，各进各的；本模块在同一个中断函数里按顺序处理：先收、再发。
//
// 变量谁改谁读（两边各动各的指针，所以不用关中断）：
//   s_tx_head 只有主循环改，s_tx_tail 只有中断改；
//   s_build / s_build_len 只有中断改（主循环要碰先关中断）；
//   s_rx... 没有，收是按帧存的，不用环形缓冲。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 收：按帧攒 =========================*/
/* 正在收的这一帧。只有中断改，主循环要碰先关中断（见 USART1_Reset / 取帧） */
static u8  s_build[USART1_FRAME_BUF_SIZE];
static u16 s_build_len = 0U;
static u32 s_last_tick = 0U;        /* 上一个字节是什么时候到的 */

/* 收好了、等着主循环来取的一帧。s_ready_flag 是它的"有货"标志 */
static u8  s_ready[USART1_FRAME_BUF_SIZE];
static volatile u16 s_ready_len  = 0U;
static volatile u8  s_ready_flag = 0U;

static volatile u16 s_frame_cnt = 0U;   /* 收全了几帧 */
static volatile u16 s_drop_cnt  = 0U;   /* 有几帧还没取走就被顶掉了 */
static volatile u16 s_ovf_cnt   = 0U;   /* 丢了多少字节 */

/* 上电到现在【一共收到过多少个字节】—— 不管这些字节最后凑没凑成一帧都算。
   这是排"线到底通没通"用的：数字在涨 = PA10 上确实有数据进来（波特率不对
   也会涨，只是内容是乱的）；一直纹丝不动 = 一个字节都没进来。
   main.c 的 OLED 第 4 行在还没收到整帧的时候显示的就是它。
   u32：16 位一会儿就绕回去了。32 位一次读写是原子的，主循环直接读没问题 */
static volatile u32 s_rx_cnt = 0U;

/*========================= 发：环形缓冲 =========================*/
/* s_tx_head = 主循环下一个要写的格子；s_tx_tail = 中断下一个要发的字节。
   没发走的字节数 = (head - tail) & 掩码；u16 减法自己会回绕，正好是要的效果。
   拿一格不用（head 追上 tail 就算满），所以 256 的缓冲区最多装 255 个字节 */
static u8  s_tx_buf[USART1_TX_BUF_SIZE];
static volatile u16 s_tx_head = 0U;     /* 主循环写 */
static volatile u16 s_tx_tail = 0U;     /* 中断读 */
static volatile u16 s_tx_drop = 0U;     /* 装不下、整条丢掉的指令数 */

#define USART1_TX_MASK  (USART1_TX_BUF_SIZE - 1U)

/*========================= 内部函数 =========================*/
/* 把 s_build 里攒的这一帧收尾：掐掉首尾的 \r \n，挂到 s_ready 上，然后清空。
   【调用前必须先关掉 USART1 的 RXNE 中断】（或者本来就在中断里），
   不然主循环调它、中断同时往里塞字节，就打架了 */
static void USART1_FrameDone(void)
{
    u16 n = s_build_len;
    u16 i;
    u16 k;

    /* 掐尾巴：发送方要是每帧后面跟了 \r\n，那不算数据 */
    while ((n > 0U) && ((s_build[n - 1U] == (u8)'\r') || (s_build[n - 1U] == (u8)'\n')))
    {
        n--;
    }

    /* 掐脑袋：反过来，发送方每帧【前面】是 \r\n 的也有（有些模块就这么发） */
    k = 0U;
    while ((k < n) && ((s_build[k] == (u8)'\r') || (s_build[k] == (u8)'\n')))
    {
        k++;
    }

    if (k >= n)                 /* 整帧全是换行符：不当事，直接扔 */
    {
        s_build_len = 0U;
        return;
    }

    if (s_ready_flag != 0U)     /* 上一帧还没被取走：这一帧把它顶掉 */
    {
        s_drop_cnt++;
    }

    for (i = 0U; i < (u16)(n - k); i++)
    {
        s_ready[i] = s_build[k + i];
    }
    s_ready_len = (u16)(n - k);
    s_ready_flag = 1U;
    s_frame_cnt++;

    s_build_len = 0U;
}

/* 发送缓冲区还能装多少个字节。只有主循环调（它是唯一的写者），不用关中断 */
static u16 USART1_TxFree(void)
{
    u16 used = (u16)((s_tx_head - s_tx_tail) & USART1_TX_MASK);

    return (u16)(USART1_TX_MASK - used);
}

/* 往发送队列里塞一个字节，顺便把发送中断叫起来。
   满了就直接丢（返回 0），绝不死等 —— 主循环不能在这儿卡住 */
static u8 USART1_TxPush(u8 b)
{
    u16 next = (u16)((s_tx_head + 1U) & USART1_TX_MASK);

    if (next == s_tx_tail)      /* 下一格就是尾巴，说明满了 */
    {
        return 0U;
    }

    s_tx_buf[s_tx_head] = b;
    s_tx_head = next;

    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);   /* 叫中断起来干活（已经在发的话这句是白叫） */

    return 1U;
}

/*========================= 初始化 =========================*/
void USART1_Init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 时钟：PA9/PA10 在 GPIOA；USART1 挂在 APB2 上（串口3 是 APB1，别记混） */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    /* PA9 -> USART1_TX（发给屏），PA10 -> USART1_RX（收屏的触摸/按键）。
       F4 上这俩脚的复用功能号是 AF7 */
    GPIO_PinAFConfig(GPIOA, USART1_TX_PIN_SRC, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, USART1_RX_PIN_SRC, GPIO_AF_USART1);

    GPIO_InitStructure.GPIO_Pin   = USART1_TX_RX_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;       /* 复用功能 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;       /* RX 上拉：线没插的时候别悬空乱收 */
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 串口本体：8 位数据、1 位停止、无校验、无流控，收发都要。
       【收和发用同一个波特率】—— 屏必须和 bound 这个值一致 */
    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);

    /* 只开 RXNE（收到一个字节）这一个中断源。
       TXE 这里【绝对不能】开：队列是空的，DR 一上来就是空的，TXE 中断会一直进、
       一直进，主循环就再也跑不动了。TXE 由 USART1_TxPush() 在有字节要发的时候现开。
       另外故意没开错误中断（CR3 的 EIE）：硬件溢出 ORE 在中断里收字节的时候顺手就清掉了 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = USART1_IRQ_PREEMPT;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = USART1_IRQ_SUB;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART1_Reset();     /* 收缓冲清干净，重复初始化时不留上次的半帧数据 */
}

/*========================= 中断：收一个字节 + 发下一个字节 =========================*/
void USART1_IRQWork(void)
{
    u8  res;
    u32 now;

    /* ---------------- 先收 ---------------- */
    /* 有字节到了。USART_GetFlagStatus 会先读一次 SR，紧接着下面读 DR，
       这一对读下来，ORE（硬件溢出）也一起清掉了 —— 就是老资料里说的
       "读 SR 再读 DR"。少读一个，ORE 就一直挂着，后面一个字节都收不进来 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
    {
        res = (u8)USART_ReceiveData(USART1);
        now = Tick_Get();

        s_rx_cnt++;         /* 收到一个字节算一个（凑没凑成帧都算） */

        /* 距离上一个字节空得太久了 -> 上一帧到这儿就算收完了 */
        if ((s_build_len > 0U) && (Tick_Elapsed(s_last_tick) >= USART1_FRAME_GAP_MS))
        {
            USART1_FrameDone();
        }

        s_last_tick = now;

        if (s_build_len < USART1_FRAME_BUF_SIZE)
        {
            s_build[s_build_len] = res;
            s_build_len++;
        }
        else
        {
            /* 一帧超过上限：把这一满帧先收走，这个字节开新的一帧。
               清空之后 s_build_len = 0，下面这一格一定放得下 */
            USART1_FrameDone();
            s_build[s_build_len] = res;
            s_build_len++;
            s_ovf_cnt++;
        }
    }

    /* 万一只剩下 ORE 挂着（硬件真丢过字节），也得读一下 DR 把它清掉 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->DR;
        s_ovf_cnt++;
    }

    /* ---------------- 再发 ---------------- */
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        if (s_tx_tail != s_tx_head)
        {
            USART_SendData(USART1, s_tx_buf[s_tx_tail]);
            s_tx_tail = (u16)((s_tx_tail + 1U) & USART1_TX_MASK);
        }
        else
        {
            /* 发空了：把 TXE 中断关掉。不关的话 DR 空着，TXE 一直是置位的，
               中断会没完没了地进（这一条是初学最常踩的坑） */
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }
}

/*========================= 取数据：主循环这边 =========================*/
u8 USART1_FrameReady(void)
{
    if (s_ready_flag != 0U)
    {
        return 1U;
    }

    /* 光看标志还不够：发送方"发完这一帧就歇了"的时候，中断里那个判断
       要等下一个字节才醒，得由这边补一刀，把最后这一帧收下来 */
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    if ((s_build_len > 0U) && (Tick_Elapsed(s_last_tick) >= USART1_FRAME_GAP_MS))
    {
        USART1_FrameDone();
    }
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    return (s_ready_flag != 0U) ? 1U : 0U;
}

int USART1_GetFrame(char *out, int max_len)
{
    int n = -1;
    int i;

    if ((out == 0) || (max_len <= 1))
    {
        return -1;
    }

    if (USART1_FrameReady() == 0U)
    {
        return -1;
    }

    /* 关掉接收中断再抄：抄的这几微秒里别让中断把 s_ready 改了。
       这期间最多来一个字节，它就蹲在硬件寄存器里，中断一开马上被接走，丢不了 */
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);

    n = (int)s_ready_len;
    if (n > (max_len - 1))
    {
        n = max_len - 1;
    }
    for (i = 0; i < n; i++)
    {
        out[i] = (char)s_ready[i];
    }
    out[n] = '\0';

    s_ready_flag = 0U;          /* 取走了 */

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    return n;
}

u16 USART1_FrameCount(void)
{
    return s_frame_cnt;
}

/* 上电到现在一共收到了多少个字节（收全没收全都算）。
   这是"线通没通"最直接的证据：发一次数据它就往上涨 = PA10 上真有数据进来
   （波特率不对也会涨，只是内容乱）；一直不动 = 一个字节都没进来 */
u32 USART1_RxCount(void)
{
    return s_rx_cnt;
}

u16 USART1_DropCount(void)
{
    return s_drop_cnt;
}

u16 USART1_OverflowCount(void)
{
    return s_ovf_cnt;
}

void USART1_Reset(void)
{
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);

    s_build_len  = 0U;
    s_ready_len  = 0U;
    s_ready_flag = 0U;

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
}

/*========================= 发给屏 =========================*/
void USART1_SendCommand(const char *cmd)
{
    const char *p;
    u16 need = (u16)(strlen(cmd) + 3U);     /* 指令 + FF FF FF */

    /* 装不下就整条不发：发半条的话屏会一直等结尾，那个控件就卡住了 */
    if (USART1_TxFree() < need)
    {
        s_tx_drop++;
        return;
    }

    for (p = cmd; *p != '\0'; p++)
    {
        (void)USART1_TxPush((u8)(*p));
    }
    (void)USART1_TxPush(0xFFU);
    (void)USART1_TxPush(0xFFU);
    (void)USART1_TxPush(0xFFU);
}

static u8 s_txt_locked = 0U;

void USART1_LockTxt(u8 lock)
{
    s_txt_locked = (lock != 0U) ? 1U : 0U;
}

void USART1_SendTxt(const char *txt)
{
    if (s_txt_locked != 0U)
    {
        return;
    }
    const char *p;
    /* 一条完整指令 = 控件名 + ".txt=\"" + 内容 + "\"" + FF FF FF，
       一共比内容多出：名字几个字 + 6（.txt=" 这 6 个）+ 1（收尾的引号）+ 3 个 FF */
    u16 need = (u16)(strlen(USART1_TXT_NAME) + 6U + strlen(txt) + 1U + 3U);

    if (USART1_TxFree() < need)
    {
        s_tx_drop++;
        return;
    }

    for (p = USART1_TXT_NAME; *p != '\0'; p++)
    {
        (void)USART1_TxPush((u8)(*p));
    }
    (void)USART1_TxPush((u8)'.');
    (void)USART1_TxPush((u8)'t');
    (void)USART1_TxPush((u8)'x');
    (void)USART1_TxPush((u8)'t');
    (void)USART1_TxPush((u8)'=');
    (void)USART1_TxPush((u8)'"');

    for (p = txt; *p != '\0'; p++)
    {
        (void)USART1_TxPush((u8)(*p));
    }

    (void)USART1_TxPush((u8)'"');
    (void)USART1_TxPush(0xFFU);
    (void)USART1_TxPush(0xFFU);
    (void)USART1_TxPush(0xFFU);
}

void USART1_SendDataFrame(const char *data)
{
    static char txt[USART1_TXT_MAX];    /* 拼好的字符串；static 放静态区，不吃栈 */
    const char *sp;
    u16 i;
    u16 k = 0U;
    u16 plus = 0U;

    /* 收到 341+231+451+123，在第 TJC_SPLIT_PLUS（默认 2）个 '+' 后面
       插入 TJC_SPLIT_CHARS（默认两个字符：反斜杠 + r），变成
       341+231+\r451+123。陶晶驰文本控件认这个写法会换行。
       数据本身没有 \r，这个 \r 是本函数插进去的。 */
    for (i = 0U; data[i] != '\0'; i++)
    {
        if (k >= (USART1_TXT_MAX - 3U))     /* 留 2 个插入字符 + 1 个 '\0' */
        {
            break;
        }

        txt[k] = data[i];
        k++;

        if (data[i] == '+')
        {
            plus++;

            /* 最后一个字符是 '+' 就不插了，后面没数据 */
            if ((plus == TJC_SPLIT_PLUS) && (data[i + 1U] != '\0'))
            {
                for (sp = TJC_SPLIT_CHARS; (*sp != '\0') && (k < (USART1_TXT_MAX - 1U)); sp++)
                {
                    txt[k] = *sp;
                    k++;
                }
            }
        }
    }

    txt[k] = '\0';

    USART1_SendTxt(txt);        /* 再套上 t0.txt="..." 和三个 FF */
}

u8 USART1_TxBusy(void)
{
    return (s_tx_head != s_tx_tail) ? 1U : 0U;
}

u16 USART1_TxDropped(void)
{
    return s_tx_drop;
}
