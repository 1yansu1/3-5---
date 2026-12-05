#include "wheel_x42s.h"
#include "tick.h"

/*
 * 车底盘四个 ZDT X42S 闭环步进，一条 TTL 总线（USART6 PC6/PC7）。
 * 协议细节和电机菜单设置见 wheel_x42s.h 文件头。
 *
 * 【改固件】WHEEL_X_FIRMWARE = 1 按 X 固件（X42S/Y42）发速度帧；
 *           实物菜单里如果是 Emm 固件，把它改成 0。
 */

#define WHEEL_X_FIRMWARE        0       /* 机械臂那两台实测是 Emm 固件；

                                           底盘电机菜单如果显示 X 固件，把这个改成 1 */

/* 1 = 四台用 X42S 多机同步：四台先收好速度（同步位=1），
   再广播 00 FF 66 6B，四台在同一时刻一起执行。
   装车后如果四个轮子完全不动（个别固件/菜单不支持同步），改成 0。 */
#define WHEEL_X_USE_SYNC        1U

/* 一圈对应多少个“原始位置单位”：
   Emm 固件：0-65535 表示一圈（x42s.c 里也是这么换算的）；
   X 固件：说明书 V1.0.2 写的是 0.1°/单位 -> 3600/圈。
   如果实测手转一圈只涨 36000（0.01°/单位），把下面改成 36000。 */
#if (WHEEL_X_FIRMWARE != 0)
#define WHEEL_X_RAW_PER_REV     3600L
#else
#define WHEEL_X_RAW_PER_REV     65536L
#endif

#define WHEEL_X_NUM             4U

/* 堵转状态轮询：每 10ms 问一台，四台 40ms 轮一遍 */
#define WHEEL_X_STATUS_MS       10U

/* 同一台电机两次清堵转的最小间隔，真卡死时也不至于狂发命令 */
#define WHEEL_X_CLEAR_GAP_MS    500U

/* 电机 ID，顺序和 MotorId_t 一致：左上 左下 右下 右上 */
static const u8 s_id[WHEEL_X_NUM] = { 1U, 2U, 3U, 4U };

/* 正速度（车往前）时给电机的方向位：0 = CW，1 = CCW。
   装好后架空试：哪个轮子反转就把这一路翻过来，同时把 s_pos_sign 也翻。 */
static const u8 s_dir_fwd[WHEEL_X_NUM] = { 0U, 0U, 0U, 0U };

/* 电机位置读数 -> “车往前为正”的符号。和 s_dir_fwd 一起翻。 */
static const s8 s_pos_sign[WHEEL_X_NUM] = { 1, 1, 1, 1 };

/*===================== 接收缓冲 =====================*/
#define WHEEL_X_RX_SIZE         256U
#define WHEEL_X_RX_MASK         (WHEEL_X_RX_SIZE - 1U)

static volatile u8  s_rx[WHEEL_X_RX_SIZE];
static volatile u16 s_rx_head;      /* 中断写 */
static volatile u16 s_rx_tail;      /* 主循环读 */

static s32 s_pos[WHEEL_X_NUM];      /* 0.1°，车往前为正 */
static s32 s_last_raw[WHEEL_X_NUM]; /* 上一次回包的原始位置（已按方向符号） */
static s32 s_cont[WHEEL_X_NUM];     /* 累积位置：单圈位置过零时自己接上 */
static u32 s_last_tick[WHEEL_X_NUM];
static u8  s_have_last[WHEEL_X_NUM];
static float s_speed[WHEEL_X_NUM];  /* 最近一次回包算出的轮速 mm/s */
static u32 s_pos_tick[WHEEL_X_NUM];
static u8  s_online[WHEEL_X_NUM];

static u8  s_poll_id;
static u32 s_poll_tick;

static u8  s_stat_id;
static u32 s_stat_tick;
static u32 s_clear_tick[WHEEL_X_NUM];

/*===================== 小工具 =====================*/
static u16 WheelX_Avail(void)
{
    return (u16)(s_rx_head - s_rx_tail);
}

static u8 WheelX_Peek(u16 ofs)
{
    return s_rx[(u16)((s_rx_tail + ofs) & WHEEL_X_RX_MASK)];
}

static void WheelX_Drop(u16 n)
{
    s_rx_tail = (u16)(s_rx_tail + n);
}

static void WheelX_Send(const u8 *buf, u8 len)
{
    u8 i;

    for (i = 0U; i < len; i++)
    {
        while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART6, (u16)buf[i]);
    }
    while (USART_GetFlagStatus(USART6, USART_FLAG_TC) == RESET)
    {
    }
}

static void WheelX_EnableOne(u8 idx)
{
    u8 f[6];

    f[0] = s_id[idx];
    f[1] = 0xF3U;
    f[2] = 0xABU;
    f[3] = 0x01U;       /* 01 = 使能 */
    f[4] = 0x00U;       /* 00 = 立即执行 */
    f[5] = 0x6BU;
    WheelX_Send(f, 6U);
}

static void WheelX_SendSpeedOne(u8 idx, float mms, u8 sync)
{
    u8  f[9];
    u8  dir;
    u16 spd;
    u32 mag10;
    float rpm;
    float mag;

    rpm = mms * 60.0f / WHEEL_X_CIRCUM_MM;
    mag = (rpm >= 0.0f) ? rpm : -rpm;

#if (WHEEL_X_FIRMWARE != 0)
    /* X 固件：速度 0.1RPM，加速 RPM/s */
    mag10 = (u32)(mag * 10.0f + 0.5f);
    if (mag10 > 30000U) { mag10 = 30000U; }
    spd = (u16)mag10;

    dir = (mms >= 0.0f) ? s_dir_fwd[idx] : (u8)(1U - s_dir_fwd[idx]);

    f[0] = s_id[idx];
    f[1] = 0xF6U;
    f[2] = dir;
    f[3] = (u8)(WHEEL_X_ACC_RPM_S >> 8);
    f[4] = (u8)(WHEEL_X_ACC_RPM_S);
    f[5] = (u8)(spd >> 8);
    f[6] = (u8)(spd);
    f[7] = (sync != 0U) ? 0x01U : 0x00U;   /* 1 = 等同步触发，0 = 立即执行 */
    f[8] = 0x6BU;
    WheelX_Send(f, 9U);
#else
    /* Emm 固件：速度 1RPM（0-3000），加速 0-255 档 */
    mag10 = (u32)(mag + 0.5f);
    if (mag10 > 3000U) { mag10 = 3000U; }
    spd = (u16)mag10;

    dir = (mms >= 0.0f) ? s_dir_fwd[idx] : (u8)(1U - s_dir_fwd[idx]);

    f[0] = s_id[idx];
    f[1] = 0xF6U;
    f[2] = dir;
    f[3] = (u8)(spd >> 8);
    f[4] = (u8)(spd);
    f[5] = 240U;        /* 加速档：越大越快 */
    f[6] = (sync != 0U) ? 0x01U : 0x00U;   /* 1 = 等同步触发，0 = 立即执行 */
    f[7] = 0x6BU;
    WheelX_Send(f, 8U);
#endif
}

static void WheelX_AskPos(u8 idx)
{
    u8 f[3];

    f[0] = s_id[idx];
    f[1] = 0x36U;
    f[2] = 0x6BU;
    WheelX_Send(f, 3U);
}

/* 多机同步触发：00 FF 66 6B。四台收到它的同一时刻执行各自存的速度 */
static void WheelX_SyncTrigger(void)
{
    u8 f[4];

    f[0] = 0x00U;
    f[1] = 0xFFU;
    f[2] = 0x66U;
    f[3] = 0x6BU;
    WheelX_Send(f, 4U);
}

/*===================== 回包解析 =====================*/
static void WheelX_SendClearOne(u8 idx)
{
    u8 f[4];

    f[0] = s_id[idx];
    f[1] = 0x0EU;
    f[2] = 0x52U;
    f[3] = 0x6BU;
    WheelX_Send(f, 4U);
}

/* 清堵转保护：闭环电机过载/卡住会锁住保护不再出力，
   清掉后下一次速度帧就能接着走。同一台 500ms 内只清一次。 */
static void WheelX_ClearStall(u8 idx)
{
    if (Tick_Elapsed(s_clear_tick[idx]) < WHEEL_X_CLEAR_GAP_MS)
    {
        return;
    }
    s_clear_tick[idx] = Tick_Get();
    WheelX_SendClearOne(idx);
}

static void WheelX_AskStatus(u8 idx)
{
    u8 f[3];

    f[0] = s_id[idx];
    f[1] = 0x3AU;
    f[2] = 0x6BU;
    WheelX_Send(f, 3U);
}


static void WheelX_Parse(void)
{
    u8  addr;
    u8  sign;
    u32 mag;
    s32 v;
    u8  idx;

    while (WheelX_Avail() >= 4U)
    {
        /* 位置回帧：[ID] 36 方向 位置(4字节,大端) 6B，共 8 字节。
           没收全就等下一轮，绝不能丢字节，否则整帧错位。 */
        if (WheelX_Peek(1U) == 0x36U)
        {
            if (WheelX_Avail() < 8U)
            {
                break;
            }
            if (WheelX_Peek(7U) != 0x6BU)
            {
                WheelX_Drop(1U);
                continue;
            }

            addr = WheelX_Peek(0U);
            if ((addr >= 1U) && (addr <= WHEEL_X_NUM))
            {
                sign = WheelX_Peek(2U);
                mag  = ((u32)WheelX_Peek(3U) << 24)
                     | ((u32)WheelX_Peek(4U) << 16)
                     | ((u32)WheelX_Peek(5U) << 8)
                     |  (u32)WheelX_Peek(6U);

                if (mag > 0x7FFFFFFFU) { mag = 0x7FFFFFFFU; }
                v = (s32)mag;
                if (sign != 0U) { v = -v; }

                idx = (u8)(addr - 1U);
                v = v * (s32)s_pos_sign[idx];

                /* 位置是绝对计数：按单圈过零处理，再换算成 0.1 度。
                   丢一帧不影响，下一次读到的仍是绝对位置。 */
                if (s_have_last[idx] != 0U)
                {
                    s32 d = v - s_last_raw[idx];
                    s32 half = (s32)(WHEEL_X_RAW_PER_REV / 2L);
                    float du;
                    u32 dtm;

                    if (d > half)       { d -= (s32)WHEEL_X_RAW_PER_REV; }
                    else if (d < -half) { d += (s32)WHEEL_X_RAW_PER_REV; }

                    du = ((float)d * WHEEL_X_UNITS_PER_REV) / (float)WHEEL_X_RAW_PER_REV;
                    s_cont[idx] += (s32)du;

                    dtm = Tick_Elapsed(s_last_tick[idx]);
                    if (dtm == 0U) { dtm = 1U; }
                    s_speed[idx] = (du / WHEEL_X_UNITS_PER_REV)
                                 * WHEEL_X_CIRCUM_MM / ((float)dtm / 1000.0f);
                }
                s_last_raw[idx]  = v;
                s_last_tick[idx] = Tick_Get();
                s_have_last[idx] = 1U;
                s_pos[idx]      = s_cont[idx];
                s_pos_tick[idx] = s_last_tick[idx];
                s_online[idx]   = 1U;
            }
            WheelX_Drop(8U);
            continue;
        }

        /* 状态回帧：[ID] 3A 状态 6B（4 字节）。
           bit2/bit3 = 堵转标志/堵转保护，置位就发 0E 52 6B 清掉。 */
        if (WheelX_Peek(1U) == 0x3AU)
        {
            if (WheelX_Peek(3U) == 0x6BU)
            {
                addr = WheelX_Peek(0U);
                if ((addr >= 1U) && (addr <= WHEEL_X_NUM))
                {
                    if ((WheelX_Peek(2U) & 0x0CU) != 0U)
                    {
                        WheelX_ClearStall((u8)(addr - 1U));
                    }
                }
                WheelX_Drop(4U);
            }
            else
            {
                WheelX_Drop(1U);
            }
            continue;
        }

        /* 其它 4 字节应答（F6/F3/0E 的 [ID] 功能码 02 6B），丢弃 */
        if (WheelX_Peek(3U) == 0x6BU)
        {
            WheelX_Drop(4U);
        }
        else
        {
            WheelX_Drop(1U);
        }
    }
}

/*===================== 对外接口 =====================*/
void WheelX_IRQHandler(void)
{
    u8 d;

    if (USART_GetITStatus(USART6, USART_IT_RXNE) != RESET)
    {
        d = (u8)(USART_ReceiveData(USART6) & 0xFFU);
        s_rx[s_rx_head & WHEEL_X_RX_MASK] = d;
        s_rx_head = (u16)(s_rx_head + 1U);
    }
}

void WheelX_Init(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;
    u8 i;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOC, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate            = WHEEL_X_UART_BAUD;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART6, &usart);
    USART_Cmd(USART6, ENABLE);
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART6_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority        = 3U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    s_rx_head = 0U;
    s_rx_tail = 0U;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        s_pos[i]       = 0;
        s_last_raw[i]  = 0;
        s_cont[i]      = 0;
        s_last_tick[i] = 0U;
        s_have_last[i] = 0U;
        s_speed[i]     = 0.0f;
        s_pos_tick[i]  = 0U;
        s_online[i]    = 0U;
        s_clear_tick[i] = Tick_Get();
    }

    s_poll_id   = 0U;
    s_poll_tick = Tick_Get();

    s_stat_id   = 0U;
    s_stat_tick = Tick_Get();

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_EnableOne(i);
        WheelX_SendClearOne(i);   /* 上电先清一次堵转保护 */
        WheelX_SendSpeedOne(i, 0.0f, 0U);
    }
}

void WheelX_Task(void)
{
    u8 idx;

    WheelX_Parse();

    if (Tick_Elapsed(s_poll_tick) >= WHEEL_X_POLL_MS)
    {
        s_poll_tick = Tick_Get();
        idx = s_poll_id;
        s_poll_id = (u8)((s_poll_id + 1U) % WHEEL_X_NUM);
        WheelX_AskPos(idx);
    }

    if (Tick_Elapsed(s_stat_tick) >= WHEEL_X_STATUS_MS)
    {
        s_stat_tick = Tick_Get();
        WheelX_AskStatus(s_stat_id);
        s_stat_id = (u8)((s_stat_id + 1U) % WHEEL_X_NUM);
    }
}

void WheelX_SetSpeedAll(const s16 *mms)
{
    u8 i;
    u8 sync;

    sync = (WHEEL_X_USE_SYNC != 0U) ? 1U : 0U;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(i, (float)mms[i], sync);
    }

    /* 四台都收完再一起触发，差几毫秒的问题就没了 */
    if (sync != 0U)
    {
        WheelX_SyncTrigger();
    }
}

/* 停机顺序：左、右、右、左。
   四帧还是依次发（立即执行，保证一定能停），但把左右两侧的平均发送时刻
   对齐：刹车期间左右轮多走的距离相互抵消，不会每停一次就往一边偏。 */
static const u8 s_stop_order[WHEEL_X_NUM] = { 0U, 2U, 3U, 1U };

void WheelX_StopAll(void)
{
    u8 i;

    /* 停机用立即执行，不经过同步触发：万一触发帧丢了会停不下来 */
    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(s_stop_order[i], 0.0f, 0U);
    }
}

s32 WheelX_GetCount(u8 id)
{
    if (id >= WHEEL_X_NUM)
    {
        return 0;
    }
    return s_pos[id];
}

float WheelX_GetDistanceMM(u8 id)
{
    if (id >= WHEEL_X_NUM)
    {
        return 0.0f;
    }

    return ((float)s_pos[id] / WHEEL_X_UNITS_PER_REV) * WHEEL_X_CIRCUM_MM;
}

float WheelX_GetSpeedMMS(u8 id)
{
    if (id >= WHEEL_X_NUM)
    {
        return 0.0f;
    }
    return s_speed[id];
}

u8 WheelX_IsOnline(u8 id)
{
    if (id >= WHEEL_X_NUM)
    {
        return 0U;
    }
    /* 500ms 内没收到位置回包就算掉线 */
    return ((s_online[id] != 0U) && (Tick_Elapsed(s_pos_tick[id]) < 500U)) ? 1U : 0U;
}
