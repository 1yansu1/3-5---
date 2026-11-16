#include "maixcam.h"
#include "usart3.h"
#include "tick.h"

//////////////////////////////////////////////////////////////////////////////////
//MaixCAM2 视觉模块串口协议解析
//
// 协议（ASCII 文本行，\n 结尾；\r 由 USART3_GetLine 自动丢掉）：
//     "320,240\n"   检测到目标，x,y = 检测框中心像素坐标
//     "0,0\n"       这一帧什么都没检测到
//
// 解析刻意写得很严：只认 "[+-]数字,[+-]数字" 这一种格式，别的全算坏行。
// 波特率不对时收到的是乱码，严格一点能早点从 BadCount() 看出来，
// 而不是把一串垃圾当坐标显示出去。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 内部变量 =========================*/
/* 只在主循环里读写，不用 volatile；中断那头是 usart3.c 的环形缓冲区 */
static s16 s_x          = 0;        /* 最新坐标 */
static s16 s_y          = 0;
static u8  s_has_target = 0U;       /* 1 = 最新一行不是 "0,0" */
static u8  s_online     = 0U;       /* 1 = 最近收到过有效行 */
static u32 s_last_tick  = 0U;       /* 最近一次收到有效行的时刻 */
static u32 s_frames     = 0U;       /* 解析成功的行数 */
static u32 s_bad        = 0U;       /* 格式不对的行数 */
static u8  s_target_class    = 0U;  /* 摄像头确认的当前目标数字（T<数字>） */
static u8  s_target_switched = 0U;  /* 1 = 收到过 T<数字> 确认行 */

/* 粗加工区放置对位用的三个带数字的圆：左=1，中=2，右=3 */
static s16 s_cx[3]         = {0, 0, 0};
static s16 s_cy[3]         = {0, 0, 0};
static u8  s_circles_ok    = 0U;     /* 1 = 三个圆都看到了 */
static u32 s_circle_frames = 0U;     /* 收到过的圆坐标行数 */

/* 粗加工区放置对位：同心框拟合出的竖直切线 + 圆环中心 */
static s16 s_v[6]       = {0, 0, 0, 0, 0, 0};
static u8  s_v_ok       = 0U;     /* 1 = 切线数据有效 */
static u32 s_v_frames   = 0U;     /* 收到过的 V 行数 */

/*========================= 解析 =========================*/
/* 从 *pp 开始读一个十进制整数，成功返回 1，并把指针推到数字后面。
   最多 5 位且不超过 32767，超了就当坏行：坐标不可能这么大，
   真这么大一定是收错了（比如波特率不对收到一串数字） */
static u8 MaixCAM_ReadInt(const char **pp, s16 *out)
{
    const char *p = *pp;
    u8  neg = 0U;
    u8  digits = 0U;
    u32 v = 0U;

    if ((*p == '+') || (*p == '-'))
    {
        neg = (*p == '-') ? 1U : 0U;
        p++;
    }

    while ((*p >= '0') && (*p <= '9'))
    {
        v = (v * 10U) + (u32)(*p - '0');
        p++;
        digits++;
        if ((digits > 5U) || (v > 32767U))
        {
            return 0U;
        }
    }

    if (digits == 0U)
    {
        return 0U;
    }

    *out = (s16)(neg ? (s32)(0L - (s32)v) : (s32)v);
    *pp  = p;
    return 1U;
}

/* 解析一整行："x,y"。成功返回 1。
   前后允许空格 / 制表符，行尾的 \r 也认（GetLine 已经去掉了，这里兜底） */
static u8 MaixCAM_ParseLine(const char *line, s16 *x, s16 *y)
{
    const char *p = line;

    while ((*p == ' ') || (*p == '\t') || (*p == '\r'))
    {
        p++;
    }

    if (MaixCAM_ReadInt(&p, x) == 0U)
    {
        return 0U;
    }

    if (*p != ',')
    {
        return 0U;
    }
    p++;

    if (MaixCAM_ReadInt(&p, y) == 0U)
    {
        return 0U;
    }

    while ((*p == ' ') || (*p == '\t') || (*p == '\r'))
    {
        p++;
    }

    return (*p == '\0') ? 1U : 0U;
}

/* 解析三个圆的坐标行："Cx1,y1,x2,y2,x3,y3"。成功返回 1 */
static u8 MaixCAM_ParseCircles(const char *line, s16 *xs, s16 *ys)
{
    const char *p = &line[1];
    s16 v;
    u8  i;

    for (i = 0U; i < 6U; i++)
    {
        if (MaixCAM_ReadInt(&p, &v) == 0U)
        {
            return 0U;
        }
        /* 视觉发的是 x1,y1,x2,y2,x3,y3 交错格式，不是 x1,x2,x3,y1,y2,y3 */
        if ((i & 1U) == 0U)
        {
            xs[i / 2U] = v;
        }
        else
        {
            ys[i / 2U] = v;
        }

        if (i < 5U)
        {
            if (*p != ',')
            {
                return 0U;
            }
            p++;
        }
    }

    return (*p == '\0') ? 1U : 0U;
}

/* 解析前缀 + 6 个整数："Vx1,y1,x2,y2,x3,y3"。成功返回 1 */
static u8 MaixCAM_ParseSix(const char *line, s16 *v)
{
    const char *p = &line[1];
    u8 i;

    for (i = 0U; i < 6U; i++)
    {
        if (MaixCAM_ReadInt(&p, &v[i]) == 0U)
        {
            return 0U;
        }
        if (i < 5U)
        {
            if (*p != ',')
            {
                return 0U;
            }
            p++;
        }
    }

    return (*p == '\0') ? 1U : 0U;
}

/*========================= 对外函数 =========================*/
void MaixCAM_Init(u32 bound)
{
    USART3_Init(bound);         /* 底层：PD8/PD9 + USART3 + 接收中断 + NVIC */

    s_x          = 0;
    s_y          = 0;
    s_has_target = 0U;
    s_online     = 0U;
    s_last_tick  = Tick_Get();
    s_frames     = 0U;
    s_bad        = 0U;
    s_target_class    = 0U;
    s_cx[0] = 0;
    s_cx[1] = 0;
    s_cx[2] = 0;
    s_cy[0] = 0;
    s_cy[1] = 0;
    s_cy[2] = 0;
    s_circles_ok    = 0U;
    s_circle_frames = 0U;
    s_v[0] = 0;
    s_v[1] = 0;
    s_v[2] = 0;
    s_v[3] = 0;
    s_v[4] = 0;
    s_v[5] = 0;
    s_v_ok     = 0U;
    s_v_frames = 0U;
    s_target_switched = 0U;
}

void MaixCAM_Task(void)
{
    char line[MAIXCAM_LINE_MAX];
    s16  x;
    s16  y;
    int  len;

    /* 一次把攒着的完整行全取完。GetLine 没有整行时返回 -1，不是出错 */
    while ((len = USART3_GetLine(line, (int)sizeof(line))) >= 0)
    {
        if (len == 0)
        {
            continue;           /* 空行不算坏行 */
        }

        /* 摄像头切换目标的确认行："T2" / "T3" / "T1"（T + 一位数字）。
           这不是坐标行，解析后设置标志，让 main.c 知道可以等新目标的坐标了 */
        if ((line[0] == 'T') && (line[1] >= '0') && (line[1] <= '9'))
        {
            const char *p = &line[2];

            while ((*p == ' ') || (*p == '\t'))
            {
                p++;
            }

            if (*p == '\0')
            {
                s_target_class    = (u8)(line[1] - '0');
                s_target_switched = 1U;
                s_online          = 1U;
                s_last_tick       = Tick_Get();
                continue;
            }
        }

        /* 三个带数字的圆（粗加工区放置对位）：Cx1,y1,x2,y2,x3,y3 */
        if (line[0] == 'C')
        {
            s16 xs[3];
            s16 ys[3];
            u8  k;

            if (MaixCAM_ParseCircles(line, xs, ys) != 0U)
            {
                for (k = 0U; k < 3U; k++)
                {
                    s_cx[k] = xs[k];
                    s_cy[k] = ys[k];
                }

                /* 中间的圆（圆2）是位置对位的依据：它在就算数据有效。
                   两边的圆只是用来算水平角，缺一个 Place_Task 里单独判断 */
                if ((xs[1] == 30000) || (ys[1] == 30000))
                {
                    s_circles_ok = 0U;
                }
                else
                {
                    s_circles_ok = 1U;
                }
                s_circle_frames++;
                s_online    = 1U;
                s_last_tick = Tick_Get();
            }
            else
            {
                s_bad++;
            }
            continue;
        }

        /* 粗加工区放置对位：同心框的竖直切线
           "Vtx1,ty1,tx2,ty2,rx,ry" */
        if (line[0] == 'V')
        {
            s16 vals[6];
            u8  k;

            if (MaixCAM_ParseSix(line, vals) != 0U)
            {
                s_v_ok = ((vals[0] != 0) || (vals[1] != 0)) ? 1U : 0U;
                for (k = 0U; k < 6U; k++)
                {
                    s_v[k] = vals[k];
                }
                s_v_frames++;
                s_online    = 1U;
                s_last_tick = Tick_Get();
            }
            else
            {
                s_bad++;
            }
            continue;
        }

        if (MaixCAM_ParseLine(line, &x, &y) == 0U)
        {
            s_bad++;
            continue;
        }

        s_x          = x;
        s_y          = y;
        s_has_target = ((x != 0) || (y != 0)) ? 1U : 0U;
        s_online     = 1U;
        s_last_tick  = Tick_Get();
        s_frames++;
    }

    /* 超时：摄像头没在发数据（拔线 / 断电 / 波特率不对）就标掉线，
       顺便把目标标志清掉，OLED 上就不会一直挂着最后一帧的旧坐标 */
    if (s_online != 0U)
    {
        if (Tick_Elapsed(s_last_tick) >= MAIXCAM_TIMEOUT_MS)
        {
            s_online     = 0U;
            s_circles_ok = 0U;
            s_v_ok = 0U;
            s_has_target = 0U;
        }
    }
}

u8 MaixCAM_Online(void)
{
    return s_online;
}

u8 MaixCAM_HasTarget(void)
{
    return s_has_target;
}

void MaixCAM_GetCoord(s16 *x, s16 *y)
{
    if (x != 0)
    {
        *x = s_x;
    }
    if (y != 0)
    {
        *y = s_y;
    }
}

/* STM32 -> 摄像头：发一段短文本。USART3_SendString 是逐字节等 TXE 的阻塞发送，
   115200 下 1 字节约 87us，7 个字符不到 1ms，不会明显拖慢主循环。 */
void MaixCAM_SendString(const char *str)
{
    if (str != 0)
    {
        USART3_SendString(str);
    }
}

u8 MaixCAM_TargetClass(void)
{
    return s_target_class;
}

u8 MaixCAM_TargetSwitched(void)
{
    return s_target_switched;
}

void MaixCAM_ClearTargetSwitched(void)
{
    s_target_switched = 0U;
}

/* 1 = 中间的圆（圆2）看到了：位置对位用；两边圆在 Place_Task 里另外判断 */
u8 MaixCAM_HasCircles(void)
{
    return s_circles_ok;
}

/* 取三个圆的坐标。指针不能是 0 */
void MaixCAM_GetCircles(s16 *xs, s16 *ys)
{
    u8 i;

    for (i = 0U; i < 3U; i++)
    {
        xs[i] = s_cx[i];
        ys[i] = s_cy[i];
    }
}

/* 收到过的圆坐标行数：用来判断数据是不是新的一帧 */
u32 MaixCAM_CircleFrames(void)
{
    return s_circle_frames;
}

void MaixCAM_ClearCircles(void)
{
    s_circles_ok = 0U;
}

/* 1 = 竖直切线数据有效 */
u8 MaixCAM_HasVLine(void)
{
    return s_v_ok;
}

/* 取切线数据：v[0..3] = 切线上两点，v[4],v[5] = 圆环中心 */
void MaixCAM_GetVLine(s16 *v)
{
    u8 i;

    for (i = 0U; i < 6U; i++)
    {
        v[i] = s_v[i];
    }
}

u32 MaixCAM_VFrames(void)
{
    return s_v_frames;
}

u32 MaixCAM_FrameCount(void)
{
    return s_frames;
}

u32 MaixCAM_BadCount(void)
{
    return s_bad;
}
