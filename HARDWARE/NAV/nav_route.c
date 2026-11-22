#include "nav_route.h"
#include "nav_astar.h"
#include "car_pid.h"
#include "imu.h"
#include "oled_i2c.h"
#include "tick.h"

/*============================ 可调参数 ============================*/
/* 启停区 1：车中心放在 (2225, 175) mm，车头朝图左（场地角 180°）。
   如果实际摆放方向不一样，改 NAV_START_HEADING：
     0 = 图右，90 = 图下，180 = 图左，270 = 图上 */
#define NAV_START_CX            44U
#define NAV_START_CY            3U
#define NAV_START_HEADING       180U

#define NAV_LINE_SPEED          420     /* 直行速度 mm/s */
#define NAV_TURN_SPEED          280     /* 原地转弯速度 mm/s */

/* 直线距离整体放大百分比：真车会打滑、实际走不到编码器算的距离，
   105 = 每段直线多走 5%。回启停区最后一段不加，免得顶墙。 */
#define NAV_DIST_GAIN_PCT       100    /* 100 = 不放大；只靠每站的额外距离微调 */

/* 起步先斜走一段（车头方向不变），然后照常走 A* 路线。
   NAV_START_DIAG_SIDE：0 = 车头左前方，1 = 车头右前方。 */
#define NAV_DIAG_SPEED          350     /* 斜走速度 mm/s */
#define NAV_START_DIAG_MM       250     /* 斜走距离 mm（落点格 40，二维码前不再向右挪） */
#define NAV_START_DIAG_SIDE     0U      /* 0 = 车头左前（图左下） */
#define NAV_TURN_TOL            2.0f    /* 差这么小就不再转 */

/* 原料区抓完、第一次转向（通常是 90 度）单独补偿：
   负值 = 少转，正值 = 多转；只影响离开原料区这一次，其他转弯不变。 */
#define NAV_RAW_LEAVE_TRIM_DEG  (0.0f)

/* 每个点位默认停多久（ms）。原料区抓取 / 粗加工区对位会等动作完成，
   完成后 Nav_ActionDone() 跳过剩余等待；其余点位只按这个时间停车。 */
#define NAV_ACTION_PAUSE_MS     4000U
#define NAV_HOME_PAUSE_MS       2000U
#define NAV_QR_WAIT_MS          4000U   /* 二维码位没扫到时最多等这么久，扫到立刻走 */

/*============================ 路线 ============================*/
typedef enum
{
    NAV_ACT_QR = 0,
    NAV_ACT_PICK_RAW,
    NAV_ACT_PLACE_ROUGH,
    NAV_ACT_PICK_ROUGH,
    NAV_ACT_PLACE_STORE,
    NAV_ACT_PASS,          /* 只路过，不停 */
    NAV_ACT_HOME
} NavAct_t;

typedef struct
{
    u8  cx;         /* 停车栅格 x */
    u8  cy;         /* 停车栅格 y */
    s16 heading;    /* 停稳后车头朝向（场地角 0/90/180/270） */
    u8  action;     /* NavAct_t，决定到站后等哪类动作 */
    u16 pause_ms;   /* 停多久 */
    s16 extra_mm;   /* 最后一段再多走这么多 mm（非整格用） */
    s16 extra_r_mm; /* 最后一段是向右时用的额外距离（和上面分开） */
    s16 extra_l_mm; /* 最后一段是向左时再额外补的距离（原料区那段用） */
    s16 extra_first_mm; /* 第一段额外距离（竖弯前那段） */
} NavStop_t;

/* 初赛第一批 + 第二批的完整流程（启停区 1 出发，最后回启停区 1）。
   栅格坐标 = 50mm/格，中心 (cx*50+25, cy*50+25)。 */
static const NavStop_t s_route[] =
{
    /* cx  cy  heading  action                 pause */
    { 40U, 25U,   0U,   NAV_ACT_QR,           1000U,   0,   0,   0,   0},  /* 二维码板前，车头朝图右 */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, -20, 160,  80, -40},  /* 原料区，车头朝图右（左侧对着原料区）；向上少走 40mm，向左多走 50mm */
    { 23U, 41U, 180U,   NAV_ACT_PLACE_ROUGH,  NAV_ACTION_PAUSE_MS,  80,   0,   0,   0},  /* 粗加工区，车头朝图左（左侧对着粗加工区）：放 3 个 */
    { 23U, 41U, 180U,   NAV_ACT_PICK_ROUGH,   0U,                    0,   0,   0,   0},  /* 原地取 3 个（同朝向） */
    {  7U, 26U, 180U,   NAV_ACT_PLACE_STORE,  NAV_ACTION_PAUSE_MS, 100,   0,  50,  80},  /* 暂存区，车头朝图左：放 3 个 */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, -20, 160,  30,   0},  /* 第二批原料区 */
    { 23U, 41U, 180U,   NAV_ACT_PLACE_ROUGH,  NAV_ACTION_PAUSE_MS,  80,   0,   0,   0},
    { 23U, 41U, 180U,   NAV_ACT_PICK_ROUGH,   0U,                    0,   0,   0,   0},
    {  7U, 26U, 180U,   NAV_ACT_PLACE_STORE,  NAV_ACTION_PAUSE_MS, 100,   0,  50,  80},  /* 第二批码垛 */
    { 44U,  3U, 180U,   NAV_ACT_HOME,         NAV_HOME_PAUSE_MS,     0,   0,   0,   0}     /* 回启停区 1 */
};

#define NAV_STOP_COUNT  (sizeof(s_route) / sizeof(s_route[0]))

/* 调试时只跑前几个点：1 = 只去二维码，2 = 再去原料区……
   整条路线是 10（当前跑全程）。试车可以先改小，确认无误再改回 10。 */
#define NAV_ROUTE_LIMIT         10U

/*============================ 路径分段 ============================*/
typedef struct
{
    u8  dir;        /* 0=图右，1=图下，2=图左，3=图上 */
    u16 steps;      /* 走几个 50mm */
    u8  ex;         /* 走完之后的栅格 */
    u8  ey;
} NavRun_t;

#define NAV_MAX_RUNS    64U

static NavRun_t s_runs[NAV_MAX_RUNS];
static u8 s_run_count;
static u8 s_run_idx;

/*============================ 执行状态 ============================*/
typedef enum
{
    NAV_ST_IDLE = 0,
    NAV_ST_DIAG,
    NAV_ST_WAIT_DIAG,
    NAV_ST_PLAN,
    NAV_ST_TURN_RUN,
    NAV_ST_WAIT_TURN,
    NAV_ST_DRIVE,
    NAV_ST_WAIT_DRIVE,
    NAV_ST_FACE,
    NAV_ST_PAUSE,
    NAV_ST_DONE,
    NAV_ST_ERROR
} NavState_t;

static u8  s_state = NAV_ST_IDLE;
static u8  s_stop_idx;
static u8  s_cx;
static u8  s_cy;
static s16 s_heading;
static s16 s_pending_heading;
static u8  s_after_turn;
static u32 s_pause_tick;
static u8  s_action_wait = 0U;   /* 1 = 正在等外部动作（原料区抓取）完成 */
static u8  s_action_skip = 0U;   /* 1 = 动作做完了，不用再等 pause_ms */
static float s_turn_extra_deg = 0.0f;  /* 下一次 Nav_StartTurn 的额外补偿，度 */
static u8  s_qr_ready = 0U;     /* 1 = 已收到二维码内容，二维码位不用等 */

/*============================ 动作入口 ============================*/
/* 原料区抓取：置 s_action_wait，main.c 每圈调 Grab_Task()；
   粗加工区放置对位：置 s_action_wait，main.c 每圈调 Place_Task()。
   两者完成后 main.c 调 Nav_ActionDone() 放行，跳过剩余 pause_ms。
   扫码位收到二维码后由 Nav_QrReady() 立刻放行，没扫到最多等 NAV_QR_WAIT_MS；
   粗加工区取料、暂存区目前只靠 pause_ms 停车等待。 */
static void Nav_ActionBegin(u8 action)
{
    s_action_wait = 0U;
    s_action_skip = 0U;

    /* 原料区：等 main.c 里的自动抓取流程做完再继续走 */
    if (action == NAV_ACT_PICK_RAW)
    {
        s_action_wait = 1U;
    }

    /* 粗加工区：等 main.c 里的三圆视觉对位做完再继续走 */
    if ((action == NAV_ACT_PLACE_ROUGH) || (action == NAV_ACT_PLACE_STORE))
    {
        s_action_wait = 1U;
    }

    /* 二维码位：等 main.c 的 QR_Task 扫到内容（Nav_QrReady）后立刻放行 */
    if (action == NAV_ACT_QR)
    {
        s_action_wait = 1U;
    }
}

/* 1 = 正在等外部动作（main 每圈来问） */
u8 Nav_ActionBusy(void)
{
    return s_action_wait;
}

/* 1 = 当前停车动作是粗加工区放置（main.c 据此选择三圆视觉对位） */
u8 Nav_ActionIsPlace(void)
{
    if ((s_action_wait == 0U) || (s_stop_idx >= NAV_STOP_COUNT))
    {
        return 0U;
    }

    return ((s_route[s_stop_idx].action == NAV_ACT_PLACE_ROUGH) ||
            (s_route[s_stop_idx].action == NAV_ACT_PLACE_STORE)) ? 1U : 0U;
}

/* 1 = 当前停车动作是暂存区放置（main.c 据此只放不收、也不再整定车头） */
u8 Nav_ActionIsStore(void)
{
    if ((s_action_wait == 0U) || (s_stop_idx >= NAV_STOP_COUNT))
    {
        return 0U;
    }

    return (s_route[s_stop_idx].action == NAV_ACT_PLACE_STORE) ? 1U : 0U;
}

/* 1 = 当前停车动作是二维码扫描（main.c 据此不启动抓取） */
u8 Nav_ActionIsQr(void)
{
    if ((s_action_wait == 0U) || (s_stop_idx >= NAV_STOP_COUNT))
    {
        return 0U;
    }

    return (s_route[s_stop_idx].action == NAV_ACT_QR) ? 1U : 0U;
}

/* main 通知：动作完成，可以继续走 */
void Nav_ActionDone(void)
{
    s_action_wait = 0U;
    s_action_skip = 1U;      /* 抓取已经用了时间，不再等 pause_ms */
    s_pause_tick  = Tick_Get();
}

/* main.c 收到二维码内容后调用：二维码位不用再等，立刻结束停站 */
void Nav_QrReady(void)
{
    s_qr_ready = 1U;
}

/*============================ 小工具 ============================*/
static void Nav_SetState(u8 st)
{
    s_state = st;

    if (st == NAV_ST_PAUSE)
    {
        s_pause_tick = Tick_Get();

        if ((s_stop_idx < NAV_STOP_COUNT) && (s_stop_idx < NAV_ROUTE_LIMIT))
        {
            Nav_ActionBegin(s_route[s_stop_idx].action);
        }
    }
}

static u8 Nav_PathDir(u8 x0, u8 y0, u8 x1, u8 y1)
{
    if (x1 > x0) { return 0U; }     /* 图右 */
    if (y1 > y0) { return 1U; }     /* 图下 */
    if (x1 < x0) { return 2U; }     /* 图左 */
    return 3U;                      /* 图上 */
}

/* 把 A* 的逐格路径合并成“直行多少格”的段 */
static u8 Nav_BuildRuns(void)
{
    u16 i;
    u16 j;
    u16 len;
    u16 steps;
    u8  d;
    u8  count;

    len = Nav_GetPathLen();
    s_run_count = 0U;

    if (len < 2U)
    {
        return 1U;
    }

    i = 0U;
    count = 0U;

    while ((i + 1U) < len)
    {
        d = Nav_PathDir(Nav_GetPathX(i), Nav_GetPathY(i),
                        Nav_GetPathX(i + 1U), Nav_GetPathY(i + 1U));

        steps = 1U;
        j = i + 2U;

        while (j < len)
        {
            if (Nav_PathDir(Nav_GetPathX(j - 1U), Nav_GetPathY(j - 1U),
                            Nav_GetPathX(j), Nav_GetPathY(j)) != d)
            {
                break;
            }
            steps++;
            j++;
        }

        if (count >= NAV_MAX_RUNS)
        {
            return 0U;
        }

        s_runs[count].dir   = d;
        s_runs[count].steps = steps;
        s_runs[count].ex    = Nav_GetPathX((u16)(j - 1U));
        s_runs[count].ey    = Nav_GetPathY((u16)(j - 1U));
        count++;

        i = (u16)(j - 1U);
    }

    s_run_count = count;
    return 1U;
}

/* 把车头转到 target（场地角），转完进入 after 状态。
   场地角是顺时针为正：0=图右，90=图下，180=图左，270=图上；
   CarPID_TurnAngle 是逆时针为正，所以要取反。 */
static void Nav_StartTurn(s16 target, u8 after)
{
    s16 d;
    float extra = s_turn_extra_deg;

    s_turn_extra_deg = 0.0f;

    d = (s16)target - (s16)s_heading;
    while (d > 180)  { d -= 360; }
    while (d < -180) { d += 360; }

    if ((d >= -(s16)NAV_TURN_TOL) && (d <= (s16)NAV_TURN_TOL))
    {
        s_heading = target;
        Nav_SetState(after);
        return;
    }

    if (CarPID_TurnAngleExtra((float)(-d), NAV_TURN_SPEED, extra) == 0U)
    {
        Nav_SetState(NAV_ST_ERROR);
        return;
    }

    s_pending_heading = target;
    s_after_turn      = after;
    Nav_SetState(NAV_ST_WAIT_TURN);
}

/*============================ 对外接口 ============================*/
void Nav_Init(void)
{
    Nav_BuildMap();
    s_state = NAV_ST_IDLE;
}

void Nav_Start(void)
{
    s_cx             = NAV_START_CX;
    s_cy             = NAV_START_CY;
    s_heading        = NAV_START_HEADING;
    s_stop_idx       = 0U;
    s_run_idx        = 0U;
    s_run_count      = 0U;
    s_pending_heading = 0U;
    s_after_turn     = 0U;

    Nav_SetState(NAV_ST_DIAG);
}

void Nav_Stop(void)
{
    CarPID_Stop();
    s_action_wait = 0U;
    s_action_skip = 0U;
    Nav_SetState(NAV_ST_IDLE);
}

u8 Nav_IsRunning(void)
{
    if ((s_state == NAV_ST_IDLE) ||
        (s_state == NAV_ST_DONE) ||
        (s_state == NAV_ST_ERROR))
    {
        return 0U;
    }

    return 1U;
}

/*============================ 主状态机 ============================*/
/* 斜走结束后按车头方向把假想位置移到新的栅格。
   返回 1 = 成功，0 = 新位置在障碍里。 */
static u8 Nav_UpdatePosAfterDiag(void)
{
    float d;
    float fx;
    float fy;
    float lx;
    float ly;
    s32   x;
    s32   y;
    u8    cx;
    u8    cy;

    d = (float)NAV_START_DIAG_MM * 0.70710678f;

    switch ((u8)((s_heading / 90) & 3))
    {
        case 0U:  fx = 1.0f;  fy = 0.0f;  break;   /* 车头图右 */
        case 1U:  fx = 0.0f;  fy = 1.0f;  break;   /* 车头图下 */
        case 2U:  fx = -1.0f; fy = 0.0f;  break;   /* 车头图左 */
        default:  fx = 0.0f;  fy = -1.0f; break;   /* 车头图上 */
    }

    /* 车头左侧的单位向量（场地坐标 y 向下）：左 = (fy, -fx) */
    lx = fy;
    ly = -fx;

    x = (s32)((float)((u16)s_cx * NAV_CELL_MM + NAV_CELL_MM / 2U));
    y = (s32)((float)((u16)s_cy * NAV_CELL_MM + NAV_CELL_MM / 2U));

    if (NAV_START_DIAG_SIDE == 0U)      /* 左前 */
    {
        x += (s32)(d * (fx + lx));
        y += (s32)(d * (fy + ly));
    }
    else                                /* 右前 */
    {
        x += (s32)(d * (fx - lx));
        y += (s32)(d * (fy - ly));
    }

    if (x < 0)              { x = 0; }
    if (x > NAV_FIELD_MM - 1) { x = NAV_FIELD_MM - 1; }
    if (y < 0)              { y = 0; }
    if (y > NAV_FIELD_MM - 1) { y = NAV_FIELD_MM - 1; }

    cx = (u8)(x / NAV_CELL_MM);
    cy = (u8)(y / NAV_CELL_MM);

    if (cx >= NAV_GRID_W) { cx = NAV_GRID_W - 1U; }
    if (cy >= NAV_GRID_H) { cy = NAV_GRID_H - 1U; }

    if (Nav_IsBlocked(cx, cy) != 0U)
    {
        return 0U;
    }

    s_cx = cx;
    s_cy = cy;
    return 1U;
}


void Nav_Task(void)
{
    CarPIDState_t cs;
    const NavStop_t *stop;
    u16 dist;
    s16 target;

    if ((s_state == NAV_ST_IDLE) ||
        (s_state == NAV_ST_DONE) ||
        (s_state == NAV_ST_ERROR))
    {
        return;
    }

    if ((s_stop_idx >= NAV_STOP_COUNT) || (s_stop_idx >= NAV_ROUTE_LIMIT))
    {
        Nav_SetState(NAV_ST_DONE);
        return;
    }

    cs   = CarPID_GetState();
    stop = &s_route[s_stop_idx];

    switch (s_state)
    {
        case NAV_ST_DIAG:
            if (cs != CARPID_RUNNING)
            {
                if (CarPID_DriveDiagonal((s32)NAV_START_DIAG_MM, NAV_DIAG_SPEED,
                                         (NAV_START_DIAG_SIDE != 0U) ? 1U : 0U) == 0U)
                {
                    Nav_SetState(NAV_ST_ERROR);
                }
                else
                {
                    Nav_SetState(NAV_ST_WAIT_DIAG);
                }
            }
            break;

        case NAV_ST_WAIT_DIAG:
            if (cs == CARPID_DONE)
            {
                if (Nav_UpdatePosAfterDiag() == 0U)
                {
                    Nav_SetState(NAV_ST_ERROR);
                }
                else
                {
                    Nav_SetState(NAV_ST_PLAN);
                }
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                Nav_SetState(NAV_ST_ERROR);
            }
            break;


        case NAV_ST_PLAN:
            if ((s_cx == stop->cx) && (s_cy == stop->cy))
            {
                /* 已经在这个点（比如粗加工区放下后原地取），不用再走 */
                s_run_count = 0U;
                s_run_idx   = 0U;
                Nav_SetState(NAV_ST_FACE);
            }
            else if (Nav_Plan(s_cx, s_cy, stop->cx, stop->cy, (u8)(s_heading / 90U)) == 0U)
            {
                Nav_SetState(NAV_ST_ERROR);
            }
            else if (Nav_BuildRuns() == 0U)
            {
                Nav_SetState(NAV_ST_ERROR);
            }
            else
            {
                s_run_idx = 0U;
                Nav_SetState(NAV_ST_TURN_RUN);
            }
            break;

        case NAV_ST_TURN_RUN:
            if (s_run_idx >= s_run_count)
            {
                Nav_SetState(NAV_ST_FACE);
            }
            else if (cs != CARPID_RUNNING)
            {
                target = (s16)(s_runs[s_run_idx].dir * 90U);

                /* 原料区抓完后的第一次转向单独补偿；其他转弯保持默认 */
                s_turn_extra_deg = 0.0f;
                if ((s_run_idx == 0U) && (s_stop_idx > 0U) &&
                    (s_route[s_stop_idx - 1U].action == NAV_ACT_PICK_RAW))
                {
                    s_turn_extra_deg = NAV_RAW_LEAVE_TRIM_DEG;
                }

                Nav_StartTurn(target, NAV_ST_DRIVE);
            }
            break;

        case NAV_ST_WAIT_TURN:
            if (cs == CARPID_DONE)
            {
                s_heading = s_pending_heading;
                Nav_SetState(s_after_turn);
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                Nav_SetState(NAV_ST_ERROR);
            }
            break;

        case NAV_ST_DRIVE:
            if (cs != CARPID_RUNNING)
            {
                dist = (u16)(s_runs[s_run_idx].steps * NAV_CELL_MM);

                /* 距离标定：补偿轮子打滑，最后回启停区那段不加 */
                if (stop->action != NAV_ACT_HOME)
                {
                    dist = (u16)(((u32)dist * NAV_DIST_GAIN_PCT) / 100U);
                }

                /* 最后一段可以再多走一点（用于 869 这种非整格距离） */
                if ((u8)(s_run_idx + 1U) >= s_run_count)
                {
                    dist = (u16)((s16)dist + ((s_runs[s_run_idx].dir == 0U) ? stop->extra_r_mm : stop->extra_mm));
                    if (s_runs[s_run_idx].dir == 2U)
                    {
                        /* 最后一段向左：再补一段，原料区停得不够靠左 */
                        dist = (u16)((s16)dist + stop->extra_l_mm);
                    }
                }
                else if (s_run_idx == 0U)
                {
                    dist = (u16)((s16)dist + stop->extra_first_mm);
                }

                if (CarPID_DriveDistance((s32)dist, NAV_LINE_SPEED) == 0U)
                {
                    Nav_SetState(NAV_ST_ERROR);
                }
                else
                {
                    Nav_SetState(NAV_ST_WAIT_DRIVE);
                }
            }
            break;

        case NAV_ST_WAIT_DRIVE:
            if (cs == CARPID_DONE)
            {
                s_cx = s_runs[s_run_idx].ex;
                s_cy = s_runs[s_run_idx].ey;
                s_run_idx++;

                if (s_run_idx < s_run_count)
                {
                    Nav_SetState(NAV_ST_TURN_RUN);
                }
                else
                {
                    Nav_SetState(NAV_ST_FACE);
                }
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                Nav_SetState(NAV_ST_ERROR);
            }
            break;

        case NAV_ST_FACE:
            if (cs != CARPID_RUNNING)
            {
                /* 暂存区：到位后不再整定车头，直接进入视觉对位 */
                if (stop->action == NAV_ACT_PLACE_STORE)
                {
                    if (s_run_count > 0U)
                    {
                        s_heading = (s16)(s_runs[s_run_count - 1U].dir * 90U);
                    }
                    Nav_SetState(NAV_ST_PAUSE);
                }
                else
                {
                    Nav_StartTurn(stop->heading, NAV_ST_PAUSE);
                }
            }
            break;

        case NAV_ST_PAUSE:
            /* 二维码位：扫到就立刻走；一直没扫到最多等 NAV_QR_WAIT_MS */
            if ((s_stop_idx < NAV_STOP_COUNT) &&
                (s_route[s_stop_idx].action == NAV_ACT_QR))
            {
                if ((s_qr_ready != 0U) ||
                    (Tick_Elapsed(s_pause_tick) >= NAV_QR_WAIT_MS))
                {
                    s_action_wait = 0U;
                    s_action_skip = 1U;
                }
            }

            if (s_action_wait != 0U)
            {
                break;              /* 等抓取动作完成 */
            }

            if ((s_action_skip != 0U) ||
                (Tick_Elapsed(s_pause_tick) >= stop->pause_ms))
            {
                s_action_skip = 0U;
                s_stop_idx++;
                Nav_SetState(NAV_ST_PLAN);
            }
            break;

        default:
            break;
    }
}

/*============================ OLED 显示 ============================*/
static const char *Nav_StateName(u8 st)
{
    switch (st)
    {
        case NAV_ST_IDLE:       return "IDLE";
        case NAV_ST_DIAG:       return "DIAG";
        case NAV_ST_WAIT_DIAG:  return "DIAG";
        case NAV_ST_PLAN:       return "PLAN";
        case NAV_ST_TURN_RUN:   return "TURN";
        case NAV_ST_WAIT_TURN:  return "TURN";
        case NAV_ST_DRIVE:      return "GO  ";
        case NAV_ST_WAIT_DRIVE: return "GO  ";
        case NAV_ST_FACE:       return "FACE";
        case NAV_ST_PAUSE:      return "STOP";
        case NAV_ST_DONE:       return "DONE";
        default:                return "ERR ";
    }
}

static const char *Nav_ActionName(u8 a)
{
    switch (a)
    {
        case NAV_ACT_QR:          return "QR SCAN";
        case NAV_ACT_PASS:        return "PASS";
        case NAV_ACT_PICK_RAW:    return "PICK RAW";
        case NAV_ACT_PLACE_ROUGH: return "PLACE RGH";
        case NAV_ACT_PICK_ROUGH:  return "PICK RGH";
        case NAV_ACT_PLACE_STORE: return "PLACE STO";
        case NAV_ACT_HOME:        return "HOME";
        default:                  return "?";
    }
}

void Nav_Show(void)
{
    const NavStop_t *stop;
    const char *row3;
    u16 x;
    u16 y;
    float yerr;
    int   yerr10;

    OLED_IIC_ShowString(1, 1, "NAV ");
    OLED_IIC_ShowString(1, 5, Nav_StateName(s_state));

    if ((s_stop_idx < NAV_STOP_COUNT) && (s_stop_idx < NAV_ROUTE_LIMIT))
    {
        stop = &s_route[s_stop_idx];

        OLED_IIC_ShowString(2, 1, "WP ");
        OLED_IIC_ShowNum(2, 4, (u32)(s_stop_idx + 1U), 2U);
        OLED_IIC_ShowString(2, 6, "/");
        OLED_IIC_ShowNum(2, 7, (u32)NAV_ROUTE_LIMIT, 2U);

        /* 上一次转弯剩下的误差（度，负=转过了） */
        yerr   = CarPID_GetTurnError();
        yerr10 = (int)(yerr * 10.0f + ((yerr >= 0.0f) ? 0.5f : -0.5f));
        OLED_IIC_ShowString(2, 9, "E");
        OLED_IIC_ShowFix1(2, 10, yerr10, 6U);

        if (s_state == NAV_ST_IDLE)
        {
            if (IMU_IsCalibrating() != 0U)
            {
                row3 = "WAIT IMU CAL";
            }
            else if (CarPID_YawReady() == 0U)
            {
                if (g_imu_scan_addr == 0U)
                {
                    row3 = "IMU NO ACK";
                }
                else
                {
                    row3 = "IMU NO DATA";
                }
            }
            else
            {
                row3 = "K1: START";
            }
        }
        else if (s_state == NAV_ST_DONE)
        {
            row3 = "ROUTE DONE";
        }
        else if (s_state == NAV_ST_ERROR)
        {
            row3 = "ERROR";
        }
        else
        {
            row3 = Nav_ActionName(stop->action);
        }
    }
    else
    {
        OLED_IIC_ShowString(2, 1, "ALL DONE        ");
        row3 = "K1: STOP";
    }

    OLED_IIC_ShowString(3, 1, "                ");
    OLED_IIC_ShowString(3, 1, row3);

    x = (u16)((u16)s_cx * NAV_CELL_MM + (NAV_CELL_MM / 2U));
    y = (u16)((u16)s_cy * NAV_CELL_MM + (NAV_CELL_MM / 2U));

    OLED_IIC_ShowString(4, 1, "X");
    OLED_IIC_ShowNum(4, 2, (u32)x, 4U);
    OLED_IIC_ShowString(4, 7, "Y");
    OLED_IIC_ShowNum(4, 8, (u32)y, 4U);
    OLED_IIC_ShowString(4, 13, "A");
    {
        float a = CarPID_GetYaw();   /* 实时 IMU 航向，看晃动时它跳不跳 */
        while (a >= 360.0f) { a -= 360.0f; }
        while (a < 0.0f)    { a += 360.0f; }
        OLED_IIC_ShowNum(4, 14, (u32)a, 3U);
    }
}
