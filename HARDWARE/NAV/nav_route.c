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

/* 两个启停区的起步参数。cx/cy 是 A* 格子（车中心 mm = 格×50+25）：
     启停区 1：场地右上角 (2225, 175)，车头图左，向车头左前方斜走；
     启停区 2：场地右下角 (2225, 2225)，车头图左，向车头右前方斜走。
   二维码板之后的所有点位两个区完全一样，A* 自己算路。 */
typedef struct
{
    u8  cx;
    u8  cy;
    s16 heading;
    s16 diag_mm;
    u8  diag_side;      /* 0 = 车头左前，1 = 车头右前 */
} NavStartZone_t;

static const NavStartZone_t s_start_zones[] =
{
    { NAV_START_CX, NAV_START_CY, (s16)NAV_START_HEADING, 250, 0U },  /* 启停区 1 */
    { 44U,          44U,          (s16)NAV_START_HEADING, 250, 1U }   /* 启停区 2 */
};

#define NAV_LINE_SPEED          550     /* 直行速度 mm/s */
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
/* 转完再校验：控制器按“量到的 yaw”停，但刹车后车身可能还会滑一点，
   而且每次滑多少不一样。停稳后重新量一次，超过阈值就补一个小修正，
   避免带着偏差去走下一段（180 度转完接着走长直线时最明显）。
   停稳不用死等固定时间：每 120ms 采一次 yaw，变化小于 0.2° 就算停了，
   多数情况 120~240ms 就能往下走；还在滑就继续等，最多等 900ms。 */
#define NAV_TURN_VERIFY_GAP_MS      120U   /* 每次采样间隔 */
#define NAV_TURN_VERIFY_STILL_DEG   0.2f   /* 一个间隔里 yaw 变化小于它算停稳 */
#define NAV_TURN_VERIFY_MAX_MS      900U   /* 等停稳最多等这么久 */
#define NAV_TURN_VERIFY_TOL_DEG     0.8f   /* 超过这个角度才补 */
#define NAV_TURN_VERIFY_MAX         2U     /* 最多补几次，防止来回蹭 */
#define NAV_TURN_VERIFY_SPEED       150    /* 补修正的转速 mm/s */
/* 绝对航向一致性门限：绝对目标和按模型该转的角度差超过它，
   就认为基准不可信，先把基准重新锚定到当前车头，不硬纠。 */
#define NAV_YAW_ANCHOR_TOL      15.0f

/* 原料区抓完、第一次转向（通常是 90 度）单独补偿：
   负值 = 少转，正值 = 多转；只影响离开原料区这一次，其他转弯不变。 */
#define NAV_RAW_LEAVE_TRIM_DEG  (0.0f)   /* 已并入 NAV_CW_TURN_TRIM_DEG，这里保持 0 */
/* 原料区抓完那一脚转弯单独放慢：车上带着料、机械臂还伸着，重心靠前，
   转快了收不住容易冲过头。这里只改转速，不改角度。 */
/* 现在和其他转弯同速。之前放慢到 180，转弯时间变长，顺时针系统偏差
   累积更多，通用的 NAV_CW_TURN_TRIM_DEG 是按正常转速标定的，
   转速一慢就对不上，所以又变回多转。 */
#define NAV_TURN_SPEED_RAW_LEAVE 280

/* 启停区 2 出发后的第一脚转弯：方向和原料区那一脚一样（顺时针 90 度），
   这台车顺时针转弯会系统性多转，按原料区标定出来的 4.5 度补回来。
   负值 = 少转。只影响启停区 2 出发后的第一脚，其他转弯不变。 */
/* 顺时针转弯（场地角增大、yaw 减小）统一补偿：
   实测这台车顺时针转 90 度会多转约 4.5 度，逆时针正常。
   按角度比例补（90 度补 4.5，45 度补 2.25），只影响导航转弯。 */
#define NAV_CW_TURN_TRIM_DEG      (-4.75f)   /* 负值 = 少转；90 度按这个值补 */

/* 下面这两个原来的单点补偿保留为 0，由上面的通用补偿统一处理 */
#define NAV_ZONE2_FIRST_TRIM_DEG  (0.0f)

/* 启停区 2 出发、转弯后往二维码板那段直行：A* 算出来是 750mm，
   实测车停得离板还差一截，这里单独补。按现场量到的差值调这个数。 */
#define NAV_ZONE2_QR_EXTRA_MM      100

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
static NavStop_t s_route[] =
{
    /* cx  cy  heading  action                 pause */
    { 40U, 25U,   0U,   NAV_ACT_QR,           1000U,   0,   0,   0,   0},  /* 二维码板前，车头朝图右 */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, -20, 160,  80, -40},  /* 原料区，车头朝图右（左侧对着原料区）；向上少走 40mm，向左多走 50mm */
    { 23U, 41U, 180U,   NAV_ACT_PLACE_ROUGH,  NAV_ACTION_PAUSE_MS,  80,   0,   0,   0},  /* 粗加工区，车头朝图左（左侧对着粗加工区）：放 3 个 */
    { 23U, 41U, 180U,   NAV_ACT_PICK_ROUGH,   0U,                    0,   0,   0,   0},  /* 原地取 3 个（同朝向） */
    {  7U, 26U, 180U,   NAV_ACT_PLACE_STORE,  NAV_ACTION_PAUSE_MS, 100,   0,  50,  80},  /* 暂存区，车头朝图左：放 3 个 */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, -70, 110, -20, -20},  /* 第二批原料区：暂存区过来，第一段少 20mm、第二段少 50mm */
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
    NAV_ST_QR_BACK,       /* 启停区2：扫码后转回到达时的角度 */
    NAV_ST_DONE,
    NAV_ST_ERROR
} NavState_t;

static u8  s_state = NAV_ST_IDLE;
static u8  s_stop_idx;
static u8  s_cx;
static u8  s_cy;
static s16 s_heading;
static u8  s_start_idx = 0U;                       /* 0 = 启停区1，1 = 启停区2 */
static s16 s_start_heading = (s16)NAV_START_HEADING; /* 起步时的车头角度 */
static s16 s_diag_mm = NAV_START_DIAG_MM;           /* 起步斜走距离 */
static u8  s_diag_side = NAV_START_DIAG_SIDE;       /* 起步斜走方向 */
static float s_yaw_ref;      /* 导航启动时的车头绝对角度（基准） */
static u8    s_yaw_ref_ok;   /* 1 = 基准已记录 */
static s16 s_pending_heading;
static u8  s_after_turn;
static u32 s_pause_tick;
static u8  s_action_wait = 0U;   /* 1 = 正在等外部动作（原料区抓取）完成 */
static u8  s_action_skip = 0U;   /* 1 = 动作做完了，不用再等 pause_ms */
static float s_turn_extra_deg = 0.0f;  /* 下一次 Nav_StartTurn 的额外补偿，度 */
static s16 s_turn_speed_use   = (s16)NAV_TURN_SPEED;  /* 下一次 Nav_StartTurn 用的转速，转过一次就复位 */
static u8  s_qr_ready = 0U;     /* 1 = 已收到二维码内容，二维码位不用等 */
static u8    s_qr_back_ok = 0U;        /* 1 = 扫完码要转回到达时的角度 */
static u8    s_qr_back_started = 0U;   /* 1 = 回转动作已启动 */
static float s_qr_back_yaw = 0.0f;     /* 到达二维码停稳时的 yaw */
static s16   s_qr_back_heading = 0;    /* 那个 yaw 对应的场地角度 */
static u8  s_turn_reanchor = 0U; /* 1 = 这一脚转完，把当前车头重新当成绝对角度 */
static u8  s_turn_verify_wait = 0U; /* 1 = 转完后正在等停稳再量一次 */
static u8  s_turn_verify_cnt  = 0U; /* 已经补过几次小修正 */
static u32 s_turn_verify_tick = 0U; /* 开始等待/开始补修正的时刻 */
static float s_turn_verify_yaw = 0.0f; /* 上一次采样的 yaw，用来判断停稳 */
static float s_turn_verify_yaw0 = 0.0f; /* 控制器认为转完那一刻的 yaw（校验基准） */
static u8  s_turn_verify_done_ref  = 0U; /* 当前这一转实际用的基准方式 */
static u32 s_turn_verify_start = 0U;   /* 进入“等停稳”的时刻（总超时用） */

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

/* 场地朝向（0=图右，90=图下，180=图左，270=图上，顺时针为正）
   换算成陀螺仪绝对角度（逆时针为正）。
   开机时车头朝 NAV_START_HEADING，对应 yaw = s_yaw_ref；
   场地朝向往顺时针转 1 度，yaw 就减 1 度。 */
static float Nav_HeadingToYaw(s16 heading)
{
    return s_yaw_ref - (float)((s16)heading - s_start_heading);
}

/* 绝对航向有无数个等价角（+360 还是同一个方向）。
   这里换算成离当前车头最近的那个，差保证在 ±180 内。
   少了这一步，PID 会算出 360 度的误差，车就会多转一整圈。 */
static float Nav_YawNearest(float yaw_target)
{
    float cur = CarPID_GetYaw();
    float d   = yaw_target - cur;

    while (d > 180.0f)  { d -= 360.0f; }
    while (d < -180.0f) { d += 360.0f; }

    return cur + d;
}

/* 把车头转到 target（场地角），转完进入 after 状态。
   场地角是顺时针为正：0=图右，90=图下，180=图左，270=图上；
   CarPID_TurnAngle 是逆时针为正，所以要取反。

   有基准时按【绝对角度】算该转多少：每个弯都瞄同一个绝对 yaw，
   不会一个弯一个弯地攒误差。绝对目标和模型差太多时先重新锚定基准。 */
/* 什么时候用“控制器认为转完那一刻的 yaw”当校验基准：
   1) 启停区 2 出发：起步斜走完那一转、到二维码那一转（这两转都是顺时针带补偿）；
   2) 从粗加工区那一站开始（含）后面的转弯都带补偿，同样得这么校。
   其余（启停区 1 起步到原料区之前、二维码到原料区）仍按导航名义角度。 */
static u8 Nav_TurnUseDoneRef(void)
{
    u8 i;
    u8 n;

    /* 启停区 2：起步斜走完那一转、以及到二维码那一转都是顺时针带补偿，
       这两段用完成时 yaw；二维码之后路线和启停区 1 完全一样，交回下面的规则。
       模式是每一转单独决定的，不存在“上一转”的状态带过来。 */
    if ((s_start_idx == 1U) && (s_stop_idx == 0U))
    {
        return 1U;
    }

    n = (s_stop_idx < (u8)NAV_STOP_COUNT) ? s_stop_idx : (u8)(NAV_STOP_COUNT - 1U);

    for (i = 0U; i <= n; i++)
    {
        if (s_route[i].action == NAV_ACT_PLACE_ROUGH)
        {
            return 1U;
        }
    }
    return 0U;
}


static void Nav_StartTurn(s16 target, u8 after)
{
    s16 d;
    float extra = s_turn_extra_deg;
    s16   speed = s_turn_speed_use;
    float delta;

    s_turn_extra_deg = 0.0f;
    s_turn_speed_use = (s16)NAV_TURN_SPEED;

    /* 新一轮转弯：校验状态清零，等这次转完再量 */
    s_turn_verify_wait = 0U;
    s_turn_verify_cnt  = 0U;
    s_turn_verify_done_ref = Nav_TurnUseDoneRef();

    d = (s16)target - (s16)s_heading;
    while (d > 180)  { d -= 360; }
    while (d < -180) { d += 360; }

    if ((d >= -(s16)NAV_TURN_TOL) && (d <= (s16)NAV_TURN_TOL))
    {
        s_heading = target;
        s_turn_reanchor = 0U;
        Nav_SetState(after);
        return;
    }

    delta = (float)(-d);

    if (s_yaw_ref_ok != 0U)
    {
        float df = Nav_HeadingToYaw(target) - CarPID_GetYaw();

        while (df > 180.0f)  { df -= 360.0f; }
        while (df < -180.0f) { df += 360.0f; }

        if (((df - delta) > NAV_YAW_ANCHOR_TOL) ||
            ((df - delta) < -NAV_YAW_ANCHOR_TOL))
        {
            /* 基准和现实对不上：先锚定到当前车头，这一弯按相对角度转 */
            s_yaw_ref = CarPID_GetYaw()
                      + (float)((s16)s_heading - s_start_heading);
        }
        else
        {
            delta = df;         /* 正常情况：按绝对目标转 */
        }
    }

    /* 顺时针转弯（delta 为负）统一少转一点，补掉实测的系统偏差；
       转完把当前车头重新锚定成绝对角度，直行不会把它纠回去。 */
    if ((delta < -10.0f) && (delta > -135.0f))
    {
        extra += NAV_CW_TURN_TRIM_DEG * ((-delta) / 90.0f);
        s_turn_reanchor = 1U;
    }

    if (CarPID_TurnAngleExtra(delta, speed, extra) == 0U)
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

void Nav_SelectZone(u8 zone)
{
    s_start_idx = (zone == NAV_ZONE_2) ? 1U : 0U;
}

void Nav_Start(void)
{
    const NavStartZone_t *z = &s_start_zones[s_start_idx];

    s_cx             = z->cx;
    s_cy             = z->cy;
    s_heading        = z->heading;
    s_start_heading  = z->heading;
    s_diag_mm        = z->diag_mm;
    s_diag_side      = z->diag_side;

    /* 回程最后一站（回启停区）跟着所选的区走 */
    s_route[NAV_STOP_COUNT - 1U].cx = z->cx;
    s_route[NAV_STOP_COUNT - 1U].cy = z->cy;
    s_stop_idx       = 0U;
    s_run_idx        = 0U;
    s_run_count      = 0U;
    s_pending_heading = 0U;
    s_after_turn     = 0U;
    s_turn_speed_use = (s16)NAV_TURN_SPEED;
    s_turn_reanchor  = 0U;
    s_qr_back_ok      = 0U;
    s_qr_back_started = 0U;
    s_turn_verify_done_ref  = 0U;

    /* 开机基准：这一刻车头朝 NAV_START_HEADING，记下对应绝对 yaw。 */
    s_yaw_ref_ok = 0U;
    if (CarPID_YawReady() != 0U)
    {
        s_yaw_ref    = CarPID_GetYaw();
        s_yaw_ref_ok = 1U;
    }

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

    d = (float)s_diag_mm * 0.70710678f;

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

    if (s_diag_side == 0U)      /* 左前 */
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


/* 转弯收尾：写回航向，需要时把当前车头重新锚定成绝对基准，再进下一状态。
   正常转完、和小修正没转完（超时/中止）都走这里，避免卡死或整条路线报错。 */
static void Nav_FinishTurn(void)
{
    s_turn_verify_wait = 0U;
    s_heading = s_pending_heading;

    /* 原料区那一脚带偏置角度不补偿，转完的车头就是下一次的绝对角度；
       把锚点收回来，别让后面直行把偏差再带出去。 */
    if ((s_turn_reanchor != 0U) && (s_yaw_ref_ok != 0U))
    {
        s_yaw_ref = CarPID_GetYaw()
                  + (float)((s16)s_heading - s_start_heading);
    }
    s_turn_reanchor = 0U;

    Nav_SetState(s_after_turn);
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
                if (s_yaw_ref_ok != 0U)
                {
                    CarPID_SetNextYawTarget(Nav_YawNearest(s_yaw_ref));   /* 斜走也锁开机朝向 */
                }

                if (CarPID_DriveDiagonal((s32)s_diag_mm, NAV_DIAG_SPEED,
                                         (s_diag_side != 0U) ? 1U : 0U) == 0U)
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
            /* 车在站点停稳，模块 yaw 此刻最准：重新锚定基准，
               把上一段运动中积累的漂移清零，不会一站一站叠加。 */
            if ((s_yaw_ref_ok != 0U) && (CarPID_GetState() != CARPID_RUNNING))
            {
                s_yaw_ref = CarPID_GetYaw()
                          + (float)((s16)s_heading - s_start_heading);
            }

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
                    s_turn_speed_use = (s16)NAV_TURN_SPEED_RAW_LEAVE;
                    s_turn_reanchor = 1U;
                }
                /* 启停区 2 的第一脚：同样是顺时针 90 度，一样的补偿 */
                else if ((s_run_idx == 0U) && (s_stop_idx == 0U) &&
                         (s_start_idx == 1U))
                {
                    s_turn_extra_deg = NAV_ZONE2_FIRST_TRIM_DEG;
                    s_turn_reanchor = 1U;
                }

                Nav_StartTurn(target, NAV_ST_DRIVE);
            }
            break;

        case NAV_ST_WAIT_TURN:
            if (cs == CARPID_DONE)
            {
                float e;
                float ynow;
                float dy;

                /* 主转弯完成后先看车是不是真停了：每 120ms 采一次 yaw，
                   变化小于 0.2° 就算停稳，立刻继续；还在滑就继续等
                   （最多 900ms）。大部分情况 120~240ms 就够，比死等省时间。 */
                ynow = CarPID_GetYaw();

                if (s_turn_verify_wait == 0U)
                {
                    s_turn_verify_wait  = 1U;
                    s_turn_verify_cnt   = 0U;
                    s_turn_verify_yaw   = ynow;
                    s_turn_verify_yaw0  = ynow;
                    s_turn_verify_tick  = Tick_Get();
                    s_turn_verify_start = s_turn_verify_tick;
                    break;
                }

                if (Tick_Elapsed(s_turn_verify_tick) < NAV_TURN_VERIFY_GAP_MS)
                {
                    break;                      /* 采样间隔没到 */
                }

                dy = ynow - s_turn_verify_yaw;
                if (dy < 0.0f) { dy = -dy; }

                if ((dy > NAV_TURN_VERIFY_STILL_DEG) &&
                    (Tick_Elapsed(s_turn_verify_start) < NAV_TURN_VERIFY_MAX_MS))
                {
                    s_turn_verify_yaw  = ynow;
                    s_turn_verify_tick = Tick_Get();
                    break;                      /* 还在滑，继续等 */
                }

                /* 校验基准分两种：
                   - 普通转弯：按导航名义角度（和之前一样），管住停稳后的漂移；
                   - 原料区出来那一转：带 -4.75° 补偿、故意少转一点再重新锚定，
                     按名义角度纠会把补偿又转回来，所以以“控制器认为转完那一刻
                     的 yaw”为准，只补它停稳后又漂走的部分。 */
                if ((s_turn_verify_cnt < NAV_TURN_VERIFY_MAX) &&
                    ((s_turn_verify_done_ref != 0U) || (s_yaw_ref_ok != 0U)))
                {
                    if (s_turn_verify_done_ref != 0U)
                    {
                        e = s_turn_verify_yaw0 - CarPID_GetYaw();
                    }
                    else
                    {
                        e = Nav_HeadingToYaw(s_pending_heading) - CarPID_GetYaw();
                    }

                    while (e > 180.0f)  { e -= 360.0f; }
                    while (e < -180.0f) { e += 360.0f; }

                    if ((e > NAV_TURN_VERIFY_TOL_DEG) || (e < -NAV_TURN_VERIFY_TOL_DEG))
                    {
                        s_turn_verify_cnt++;
                        s_turn_verify_yaw   = ynow;
                        s_turn_verify_tick  = Tick_Get();
                        s_turn_verify_start = s_turn_verify_tick;

                        if (CarPID_TurnAngleFine(e, (s16)NAV_TURN_VERIFY_SPEED) != 0U)
                        {
                            break;              /* 补完再回来量一次 */
                        }
                    }
                }

                Nav_FinishTurn();
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                if (s_turn_verify_wait != 0U)
                {
                    /* 小修正没转完：按当前角度收尾，别让整条路线报错 */
                    Nav_FinishTurn();
                }
                else
                {
                    Nav_SetState(NAV_ST_ERROR);
                }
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

                /* 启停区 2 的第一段（去二维码）：按现场实测补一段距离 */
                if ((s_start_idx == 1U) && (s_stop_idx == 0U) && (s_run_idx == 0U))
                {
                    dist = (u16)((s16)dist + (s16)NAV_ZONE2_QR_EXTRA_MM);
                }

                if (s_yaw_ref_ok != 0U)
                {
                    float ty = Nav_HeadingToYaw((s16)(s_runs[s_run_idx].dir * 90U));
                    float df = ty - CarPID_GetYaw();

                    while (df > 180.0f)  { df -= 360.0f; }
                    while (df < -180.0f) { df += 360.0f; }

                    /* 只在不打架的时候锁绝对航向；差太多就别硬拽，
                       按当前车头直行，避免整段路乱拐。 */
                    if ((df <= NAV_YAW_ANCHOR_TOL) && (df >= -NAV_YAW_ANCHOR_TOL))
                    {
                        /* 取最近的等价角度，否则会差 360 度、多转一圈 */
                        CarPID_SetNextYawTarget(CarPID_GetYaw() + df);
                    }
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
                    /* 启停区2：进二维码位时先记下当前车头，扫完码要转回这个角度 */
                    if ((s_start_idx == 1U) && (stop->action == NAV_ACT_QR))
                    {
                        s_qr_back_yaw     = CarPID_GetYaw();
                        s_qr_back_heading = s_heading;
                        s_qr_back_ok      = 1U;
                    }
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
                /* 启停区2：扫完码先转回到达时的角度，再继续后面的路线 */
                if (s_qr_back_ok != 0U)
                {
                    s_qr_back_started = 0U;
                    Nav_SetState(NAV_ST_QR_BACK);
                }
                else
                {
                    s_stop_idx++;
                    Nav_SetState(NAV_ST_PLAN);
                }
            }
            break;

        case NAV_ST_QR_BACK:
            /* 启停区2专用：扫码时车头转向了二维码板，扫完先转回到达时
               记下的那个绝对角度，后面的路线继续以它当基准，
               这样扫码那一转准不准都不会带进后面的直行里。 */
            if (s_qr_back_started == 0U)
            {
                float d = s_qr_back_yaw - CarPID_GetYaw();
                float mag;
                float cancel = 0.0f;

                while (d > 180.0f)  { d -= 360.0f; }
                while (d < -180.0f) { d += 360.0f; }

                if ((d < 0.2f) && (d > -0.2f))
                {
                    /* 已经在记录的角度上：不用转，直接继续 */
                    s_heading    = s_qr_back_heading;
                    s_qr_back_ok = 0U;
                    s_stop_idx++;
                    Nav_SetState(NAV_ST_PLAN);
                    break;
                }

                /* 回转按绝对角度回，不加转弯补偿 */
                mag = (d > 0.0f) ? d : -d;
                if (mag > 135.0f)     { cancel = -CAR_PID_TURN_TRIM_BIG_DEG; }
                else if (mag > 10.0f) { cancel = -CAR_PID_TURN_TRIM_DEG; }

                if (CarPID_TurnAngleExtra(d, (s16)NAV_TURN_SPEED, cancel) == 0U)
                {
                    Nav_SetState(NAV_ST_ERROR);
                }
                else
                {
                    s_qr_back_started = 1U;
                }
            }
            else if (cs == CARPID_DONE)
            {
                s_heading         = s_qr_back_heading;
                s_qr_back_ok      = 0U;
                s_qr_back_started = 0U;
                s_stop_idx++;
                Nav_SetState(NAV_ST_PLAN);
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                Nav_SetState(NAV_ST_ERROR);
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
        case NAV_ST_QR_BACK:    return "BACK";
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
