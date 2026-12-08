#include "wheel_x42s.h"
#include "app_config.h"
#include "tick.h"
#include "key.h"
#include "delay.h"

/*
 * 车底盘四个 ZDT X42S 闭环步进，一条 TTL 总线（USART6 PC6/PC7）。
 * 协议细节和电机菜单设置见 wheel_x42s.h 文件头。
 *
 * 【改固件】WHEEL_X_FIRMWARE = 1 按 X 固件（X42S/Y42）发速度帧；
 *           实物菜单里如果是 Emm 固件，把它改成 0。
 */

#define WHEEL_X_FIRMWARE        0       /* 实物菜单 FWType = Emm，所以用 0（8 字节 F6 帧、
                                           速度 1RPM、位置 65536/圈）；如果菜单切到 X 固件改成 1 */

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
#define WHEEL_X_STATUS_MS       50U

/* 同一台电机两次清堵转的最小间隔，真卡死时也不至于狂发命令 */
#define WHEEL_X_CLEAR_GAP_MS    500U

/* 电机 ID，顺序和 MotorId_t 一致：左上 左下 右下 右上 */
static const u8 s_id[WHEEL_X_NUM] = { 1U, 2U, 3U, 4U };

/* 正速度（车往前）时给电机的方向位：0 = CW，1 = CCW。
   装好后架空试：哪个轮子反转就把这一路翻过来，同时把 s_pos_sign 也翻。 */
static const u8 s_dir_fwd[WHEEL_X_NUM] = { 0U, 0U, 1U, 1U };

/* 电机位置读数 -> “车往前为正”的符号。和 s_dir_fwd 一起翻。 */
static const s8 s_pos_sign[WHEEL_X_NUM] = { 1, 1, -1, -1 };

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

/* 速度帧后台发送状态：CarPID 每 10ms 更新目标，WheelX_Task 每 2ms 发一台，
   发完四台再发同步触发。避免一次性连发多帧被电机丢掉。 */
static s16 s_tx_speed[WHEEL_X_NUM];
static u8  s_tx_state;      /* 0 = 空闲，1 = 正在发四台速度帧 */
static u8  s_tx_idx;
static u8  s_tx_sync;
static u32 s_tx_start_tick;   /* 上一轮速度序列开始时刻，普通 20ms / 转弯 10ms */
static u32 s_last_tx_tick;    /* 上一帧发送时刻，任何两帧至少间隔 2ms */
static u8  s_fast_update;     /* 1 = 转弯快速模式：10ms 一轮、不发轮询 */

/* 位置模式相对移动（转弯用）：CarPID 把每段转角折算成四个轮子的 mm，
   这里换成脉冲；四帧间隔 3ms 发完，再广播同步触发让四台一起动。 */
static s32 s_move_pulses[WHEEL_X_NUM];
static s32 s_move_last[WHEEL_X_NUM];   /* 上一次位置回包，判断是否停稳 */
static u8  s_move_still[WHEEL_X_NUM];    /* 连续静止的回包次数 */
static u8  s_move_timeout_hit;          /* 1 = 上一次位置移动超时，没正常到位 */
static u16 s_move_rpm;
static u8  s_move_acc;
static u8  s_move_state;      /* 0 空闲，1 正在发四帧，2 等走到位 */
static u8  s_move_idx;
static u32 s_move_watch_tick; /* 同步触发后的计时 */
static u32 s_move_timeout_ms;
static u8  s_move_fresh[WHEEL_X_NUM];  /* 触发后收到过新的 0x36 回包 */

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
                s_move_fresh[idx] = 1U;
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

    s_move_state = 0U;

    s_poll_id   = 0U;
    s_poll_tick = Tick_Get();

    s_stat_id   = 0U;
    s_stat_tick = Tick_Get();

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_EnableOne(i);
        delay_ms(2U);
        WheelX_SendClearOne(i);   /* 上电先清一次堵转保护 */
        delay_ms(2U);
        WheelX_SendSpeedOne(i, 0.0f, 0U);
        delay_ms(2U);
    }
}

/*===================== 位置模式（编码器） =====================*/
/* Emm 位置模式帧（13 字节）：
   [ID] FD 方向 速度H 速度L acc 脉冲3 脉冲2 脉冲1 脉冲0 模式 同步 6B
   模式 00 = 相对；同步 01 = 等 00 FF 66 6B 广播后四台一起动。
   脉冲单位 3200/圈（16 细分）；速度单位 1RPM；acc 0~255。 */
static void WheelX_SendPosOne(u8 idx, s32 pulses, u16 rpm, u8 acc)
{
    u8  f[13];
    u32 mag;
    u8  dir;

    mag = (pulses >= 0) ? (u32)pulses : (u32)(-pulses);
    dir = (pulses >= 0) ? s_dir_fwd[idx] : (u8)(1U - s_dir_fwd[idx]);

    f[0]  = s_id[idx];
    f[1]  = 0xFDU;
    f[2]  = dir;
    f[3]  = (u8)(rpm >> 8);
    f[4]  = (u8)rpm;
    f[5]  = acc;
    f[6]  = (u8)(mag >> 24);
    f[7]  = (u8)(mag >> 16);
    f[8]  = (u8)(mag >> 8);
    f[9]  = (u8)mag;
    f[10] = 0x00U;      /* 相对运动 */
    f[11] = 0x01U;      /* 等同步触发 */
    f[12] = 0x6BU;
    WheelX_Send(f, 13U);
}


void WheelX_Task(void)
{
    u8 idx;

    WheelX_Parse();

    /* 位置模式帧：每 3ms 一发，四发完再广播同步触发 */
    if (s_move_state == 1U)
    {
        if (Tick_Elapsed(s_last_tx_tick) >= 3U)
        {
            if (s_move_idx < WHEEL_X_NUM)
            {
                WheelX_SendPosOne(s_move_idx, s_move_pulses[s_move_idx],
                                  s_move_rpm, s_move_acc);
                s_move_idx++;
                s_last_tx_tick = Tick_Get();
            }
            else
            {
                WheelX_SyncTrigger();
                s_last_tx_tick    = Tick_Get();
                s_move_watch_tick = Tick_Get();
                s_move_state      = 2U;
            }
        }
        return;
    }


    /* 速度帧：每 2ms 发一台，发完四台再等 2ms 触发同步 */
    if (s_tx_state == 1U)
    {
        if (s_tx_idx < WHEEL_X_NUM)
        {
            if (Tick_Elapsed(s_last_tx_tick) >= 2U)
            {
                WheelX_SendSpeedOne(s_tx_idx, (float)s_tx_speed[s_tx_idx], s_tx_sync);
                s_tx_idx++;
                s_last_tx_tick = Tick_Get();
            }
            return;
        }

        if (s_tx_sync != 0U)
        {
            if (Tick_Elapsed(s_last_tx_tick) >= 2U)
            {
                WheelX_SyncTrigger();
                s_last_tx_tick = Tick_Get();
                s_tx_state = 0U;
            }
            return;
        }

        /* 快速模式：四帧立即执行，发完就结束，不等待触发 */
        s_tx_state = 0U;
    }

    /* 转弯快速模式不轮询位置，把 10ms 带宽全留给速度帧 */
    if (s_fast_update != 0U)
    {
        return;
    }

    /* 两帧之间至少 2ms，位置/状态轮询也在空档里发 */
    if (Tick_Elapsed(s_last_tx_tick) < 2U)
    {
        return;
    }

    if ((s_move_state == 0U) &&
        (Tick_Elapsed(s_stat_tick) >= WHEEL_X_STATUS_MS))
    {
        s_stat_tick = Tick_Get();
        WheelX_AskStatus(s_stat_id);
        s_stat_id = (u8)((s_stat_id + 1U) % WHEEL_X_NUM);
        s_last_tx_tick = Tick_Get();
    }
    else if (Tick_Elapsed(s_poll_tick) >= WHEEL_X_POLL_MS)
    {
        s_poll_tick = Tick_Get();
        idx = s_poll_id;
        s_poll_id = (u8)((s_poll_id + 1U) % WHEEL_X_NUM);
        WheelX_AskPos(idx);
        s_last_tx_tick = Tick_Get();
    }
}

/* 停车状态下同步读四台当前位置：CarPID 取基准前调用。
   位置模式转弯后个别轮子的 0x36 回包可能没跟上，基准一旦取到旧值，
   后面每一段直线都会多走/少走，跑几段后累计误差越来越大。 */
void WheelX_SyncPositions(void)
{
    u8  i;
    u32 t0;

    /* 丢掉还没发完的速度/位置序列 */
    s_tx_state      = 0U;
    s_tx_idx        = 0U;
    s_tx_start_tick = 0U;
    s_move_state    = 0U;

    if (Tick_Elapsed(s_last_tx_tick) < 2U)
    {
        delay_ms(2U);
    }

    /* 四台依次问位置，帧间隔 2ms，避免电机丢帧 */
    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_AskPos(i);
        delay_ms(2U);
    }

    /* 等回包；等待期间手动跑解析器 */
    t0 = Tick_Get();
    while (Tick_Elapsed(t0) < 30U)
    {
        WheelX_Parse();
        delay_ms(1U);
    }

    s_last_tx_tick = Tick_Get();
    s_poll_tick    = Tick_Get();
}

void WheelX_SetSpeedAll(const s16 *mms)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        s_tx_speed[i] = mms[i];
    }
    /* 转弯快速模式：不排队、不等同步触发，四帧立即执行，10ms 一轮；
       普通直行：20ms 一轮，中间 10ms 留给位置轮询。 */
    s_tx_sync = (s_fast_update != 0U) ? 0U
                                     : ((WHEEL_X_USE_SYNC != 0U) ? 1U : 0U);

    if (s_tx_state == 0U)
    {
        u32 period = (s_fast_update != 0U) ? 10U : 20U;

        if ((s_tx_start_tick == 0U) || (Tick_Elapsed(s_tx_start_tick) >= period))
        {
            s_tx_state      = 1U;
            s_tx_idx        = 0U;
            s_tx_start_tick = Tick_Get();
        }
    }
}

/* 转弯时切快速模式：10ms 一轮、不发位置轮询、纯陀螺仪 */
void WheelX_SetFastUpdate(u8 fast)
{
    s_fast_update = (fast != 0U) ? 1U : 0U;
}

/* 位置模式相对移动：mm[i] 是第 i 个轮子要走的弧长（+ = 向前）。
   转弯时四个轮子同号/反号由 CarPID 算好，这里只负责换算和排队。 */
void WheelX_MoveRelativeMM(const float mm[4], float speed_mms, u8 acc)
{
    float max_arc = 0.0f;
    float arc;
    float pulses_f;
    float rpm;
    u32   tmo;
    u16   rpm_u;
    s32   pulses;
    u8    i;

    if (mm == 0)
    {
        return;
    }

    /* 轮速 mm/s -> 电机 RPM；位置模式速度单位 1RPM */
    rpm = (speed_mms >= 0.0f) ? speed_mms : -speed_mms;
    rpm = rpm * 60.0f / WHEEL_X_CIRCUM_MM;
    if (rpm < 1.0f)    { rpm = 1.0f; }
    if (rpm > 3000.0f) { rpm = 3000.0f; }
    rpm_u = (u16)(rpm + 0.5f);

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        arc = mm[i];
        if (arc < 0.0f) { arc = -arc; }
        if (arc > max_arc) { max_arc = arc; }

        pulses_f = mm[i] / WHEEL_X_CIRCUM_MM * WHEEL_X_POS_PULSES_PER_REV;
        pulses = (pulses_f >= 0.0f) ? (s32)(pulses_f + 0.5f)
                                    : (s32)(pulses_f - 0.5f);
        if ((pulses == 0) && (mm[i] != 0.0f))
        {
            pulses = (mm[i] > 0.0f) ? 1 : -1;
        }

        s_move_pulses[i] = pulses;
        s_move_last[i]   = s_pos[i];
        s_move_still[i]  = 0U;
        s_move_fresh[i]  = 0U;
    }

    /* 超时 = 最大弧长按巡航速度走 + 加减速/通信余量 */
    tmo = (u32)((max_arc / ((float)rpm_u * WHEEL_X_CIRCUM_MM / 60.0f)) * 1000.0f) + 700U;
    if (tmo < 300U)  { tmo = 300U; }
    if (tmo > 5000U) { tmo = 5000U; }

    s_move_rpm        = rpm_u;
    s_move_acc        = acc;
    s_move_state      = 1U;
    s_move_idx        = 0U;
    s_move_timeout_hit = 0U;
    s_move_watch_tick = Tick_Get();
    s_move_timeout_ms = tmo;

    /* 丢掉还没发完的速度序列，避免和位置帧抢总线 */
    s_tx_state      = 0U;
    s_tx_idx        = 0U;
    s_tx_start_tick = 0U;
}

/* 位置模式是否还在走：四台都连续两次位置回包变化很小，才算停稳；
   超时也放行，让陀螺仪复核兜底。 */
u8 WheelX_PosMoveBusy(void)
{
    u8 i;
    u8 done = 1U;

    if (s_move_state == 1U)
    {
        return 1U;
    }
    if (s_move_state != 2U)
    {
        return 0U;
    }

    /* 触发后至少等 30ms，让四台都收到广播、位置回包刷新 */
    if (Tick_Elapsed(s_move_watch_tick) < 30U)
    {
        return 1U;
    }

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        if (s_move_fresh[i] != 0U)
        {
            /* 新回包和上次比：还在动就清零静止计数；
               连续两次变化都很小，就认为这个轮子已经停稳。 */
            if ((s_pos[i] - s_move_last[i] > (s32)CAR_PID_TURN_ENC_DONE_UNITS) ||
                (s_pos[i] - s_move_last[i] < -(s32)CAR_PID_TURN_ENC_DONE_UNITS))
            {
                s_move_still[i] = 0U;
            }
            else if (s_move_still[i] < 3U)
            {
                s_move_still[i]++;
            }

            s_move_last[i]  = s_pos[i];
            s_move_fresh[i] = 0U;
        }

        if (s_move_still[i] < 2U)
        {
            done = 0U;
        }
    }

    if (done != 0U)
    {
        s_move_state = 0U;
        return 0U;
    }

    if (Tick_Elapsed(s_move_watch_tick) >= s_move_timeout_ms)
    {
        s_move_timeout_hit = 1U;
        s_move_state = 0U;
        return 0U;
    }

    return 1U;
}

/* 上一次位置移动是不是超时放行的（没看到停稳）。CarPID 用它决定
   要不要拿这次实测角度去标定弧长比例，避免半路卡住时把比例带偏。 */
u8 WheelX_PosMoveTimedOut(void)
{
    return s_move_timeout_hit;
}


/* 台架测试用：四台重新使能、清一次堵转 */
void WheelX_EnableAll(void)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_EnableOne(i);
    }
}

void WheelX_ClearStallAll(void)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendClearOne(i);
    }
}

/* 四轮速度直接执行，不走多机同步触发（sync = 0） */
void WheelX_SetSpeedAllNoSync(const s16 *mms)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(i, (float)mms[i], 0U);
    }
}

/* 四轮速度帧之间留 2ms，防止电机 UART 背靠背收帧时丢帧。
   sync=1 时四台先缓存，最后统一触发；sync=0 时逐台立即执行。 */
void WheelX_SetSpeedAllSpaced(const s16 *mms, u8 sync)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(i, (float)mms[i], sync);
        delay_ms(2U);
    }

    if (sync != 0U)
    {
        delay_ms(2U);
        WheelX_SyncTrigger();
    }
}

/* 单台速度直接执行，不走多机同步触发（台架测试用） */
void WheelX_SetSpeedOneNoSync(u8 idx, s16 mms)
{
    if (idx >= WHEEL_X_NUM)
    {
        return;
    }
    WheelX_SendSpeedOne(idx, (float)mms, 0U);
}

/* 运行中改 USART6 波特率（台架测试用） */
void WheelX_SetBaud(u32 baud)
{
    USART_InitTypeDef usart;

    USART_Cmd(USART6, DISABLE);
    USART_StructInit(&usart);
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART6, &usart);
    USART_Cmd(USART6, ENABLE);
}

/* 停机顺序：左、右、右、左。
   四帧还是依次发（立即执行，保证一定能停），但把左右两侧的平均发送时刻
   对齐：刹车期间左右轮多走的距离相互抵消，不会每停一次就往一边偏。 */
static const u8 s_stop_order[WHEEL_X_NUM] = { 0U, 2U, 3U, 1U };

void WheelX_StopAll(void)
{
    u8 i;
    u8 f[5];

    /* 丢掉还没发完的速度序列，避免停止后又被触发跑起来 */
    s_tx_state      = 0U;
    s_tx_idx        = 0U;
    s_tx_start_tick = 0U;
    s_move_state    = 0U;

    /* 停机用立即执行，不经过同步触发；每帧间隔 2ms，否则电机会丢帧 */
    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(s_stop_order[i], 0.0f, 0U);
        delay_ms(2U);
    }

    /* 再发一条立即停止命令：F6 速度 0 在位置模式/异常状态下可能停不住 */
    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        f[0] = s_id[s_stop_order[i]];
        f[1] = 0xFEU;
        f[2] = 0x98U;
        f[3] = 0x00U;
        f[4] = 0x6BU;
        WheelX_Send(f, 5U);
        delay_ms(2U);
    }

    s_last_tx_tick = Tick_Get();
}

/* 台架用：StopAll 现在本身就是带间隔的，保留这个别名给测试调用 */
void WheelX_StopAllSlow(void)
{
    WheelX_StopAll();
}

/* 方向测试：上电后四轮一直正转，1 秒重发一次，方便逐个看轮子方向。
   轮子必须架空。测完把 WHEEL_DIR_TEST_ENABLE 改回 0。 */
void WheelX_DirectionTest(void)
{
    static const s16 fwd[WHEEL_X_NUM] = { 150, 150, 150, 150 };
    u8 i;

    WheelX_StopAll();
    delay_ms(200U);

    for (;;)
    {
        WheelX_SetSpeedAll(fwd);
        for (i = 0U; i < 100U; i++)   /* 1 秒，同时让后台把四帧发出去 */
        {
            WheelX_Task();
            delay_ms(10U);
        }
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

u8 WheelX_AnyOnline(void)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        if (WheelX_IsOnline(i) != 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

/* 上电以来 USART6 一共收到多少字节（不看解析结果，台架诊断用） */
u16 WheelX_RxCount(void)
{
    return s_rx_head;
}


/* 台架自检用：四轮速度帧直接执行，不等待多机同步触发。 */
static void WheelX_SendSpeedAllNow(const s16 *mms)
{
    u8 i;

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_SendSpeedOne(i, (float)mms[i], 0U);
    }
}

/* 底盘台架自检：不依赖 IMU、导航和屏幕。
   上电先自动正转 1 秒、反转 1 秒；之后 K1 短按正转、PE1 按下反转。
   轮子必须架空。测完把 WHEEL_BENCH_TEST_ENABLE 改回 0。 */
void WheelX_BenchTest(void)
{
    static const s16 fwd[WHEEL_X_NUM] = { 150, 150, 150, 150 };
    static const s16 rev[WHEEL_X_NUM] = { -150, -150, -150, -150 };
    GPIO_InitTypeDef gpio;
    u8 i;
    u8 led = 0U;

    /* 板载 D2 焊在 PA1 上（原 LED2，低电平点亮）。没有 OLED 时用它当心跳：
       上电先亮 300ms，之后空闲时每 200ms 翻转一次。 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_RESET);
    delay_ms(300U);
    GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);

    for (i = 0U; i < WHEEL_X_NUM; i++)
    {
        WheelX_EnableOne(i);
        WheelX_SendClearOne(i);
    }
    WheelX_StopAll();
    delay_ms(500U);

    WheelX_SendSpeedAllNow(fwd);
    delay_ms(1000U);
    WheelX_StopAll();
    delay_ms(500U);
    WheelX_SendSpeedAllNow(rev);
    delay_ms(1000U);
    WheelX_StopAll();

    /* 位置查询 300ms：电机回包就说明串口通了（D2 常亮） */
    for (i = 0U; i < 30U; i++)
    {
        WheelX_Task();
        delay_ms(10U);
    }

    for (;;)
    {
        if (KEY_Scan(0U) == WKUP_PRES)
        {
            for (i = 0U; i < WHEEL_X_NUM; i++)
            {
                WheelX_EnableOne(i);
                WheelX_SendClearOne(i);
            }
            WheelX_SendSpeedAllNow(fwd);
            delay_ms(1000U);
            WheelX_StopAll();
        }
        else if (KEY2_Scan() == KEY2_PRES)
        {
            for (i = 0U; i < WHEEL_X_NUM; i++)
            {
                WheelX_EnableOne(i);
                WheelX_SendClearOne(i);
            }
            WheelX_SendSpeedAllNow(rev);
            delay_ms(1000U);
            WheelX_StopAll();
        }

        for (i = 0U; i < 20U; i++)
        {
            WheelX_Task();
            delay_ms(10U);
        }

        if (WheelX_AnyOnline() != 0U)
        {
            GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_RESET);   /* 常亮 = 至少一台回位置包 */
        }
        else
        {
            led ^= 1U;
            GPIO_WriteBit(GPIOA, GPIO_Pin_1, (led != 0U) ? Bit_RESET : Bit_SET);
        }
        delay_ms(200U);
    }
}

/* 串口回环自检：拔掉电机总线，PC6 和 PC7 短接。
   每 300ms 发 4 个字节，收到一模一样的就常亮 D2，收不到就慢闪。 */
void WheelX_LoopTest(void)
{
    static const u8 pat[4] = { 0x55U, 0xAAU, 0x01U, 0x7EU };
    GPIO_InitTypeDef gpio;
    u8 led = 0U;
    u8 i;
    u8 ok;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);

    for (;;)
    {
        s_rx_head = 0U;
        s_rx_tail = 0U;

        WheelX_Send(pat, 4U);

        ok = 0U;
        for (i = 0U; i < 50U; i++)
        {
            delay_ms(1U);
            if (WheelX_Avail() >= 4U)
            {
                ok = 1U;
                break;
            }
        }

        if (ok != 0U)
        {
            for (i = 0U; i < 4U; i++)
            {
                if (WheelX_Peek(i) != pat[i])
                {
                    ok = 0U;
                }
            }
        }

        if (ok != 0U)
        {
            GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_RESET);   /* 常亮 = 回环通过 */
        }
        else
        {
            led ^= 1U;
            GPIO_WriteBit(GPIOA, GPIO_Pin_1, (led != 0U) ? Bit_RESET : Bit_SET);
        }

        s_rx_tail = s_rx_head;
        delay_ms(300U);
    }
}
