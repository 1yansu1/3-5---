#include "nav_route.h"
#include "nav_astar.h"
#include "car_pid.h"
#include "imu.h"
#include "oled_i2c.h"
#include "tick.h"
#include "servo.h"
#include "radar_app.h"
#include "app_config.h"

/* 所有 NAV_ 可调参数（速度、补偿、停靠时间、起步点）都在 USER/app_config.h。 */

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
    s16 off_x_mm;   /* 停靠点相对栅格中心的绝对位置偏移：图右为正 */
    s16 off_y_mm;   /* 图下为正 */
} NavStop_t;

/* 初赛第一批 + 第二批的完整流程（启停区 1 出发，最后回启停区 1）。
   栅格坐标 = 50mm/格，中心 (cx*50+25, cy*50+25)。
   off_x/off_y = 停靠点相对栅格中心的绝对位置偏移（与路径无关，数值在 app_config.h）。 */
static NavStop_t s_route[] =
{
    /* cx  cy  heading  action                 pause                off_x             off_y */
    { 40U, 25U,   0U,   NAV_ACT_QR,           1000U,               NAV_OFF_QR_X,     NAV_OFF_QR_Y},     /* 二维码板前 */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, NAV_OFF_RAW1_X,   NAV_OFF_RAW1_Y},   /* 原料区 */
    { 23U, 41U, 180U,   NAV_ACT_PLACE_ROUGH,  NAV_ACTION_PAUSE_MS, NAV_OFF_ROUGH1_X, NAV_OFF_ROUGH1_Y}, /* 粗加工区 */
    { 23U, 41U, 180U,   NAV_ACT_PICK_ROUGH,   0U,                  NAV_OFF_ROUGH1_X, NAV_OFF_ROUGH1_Y}, /* 原地取 */
    {  7U, 26U, 270U,   NAV_ACT_PLACE_STORE,  NAV_ACTION_PAUSE_MS, NAV_OFF_STORE1_X, NAV_OFF_STORE1_Y}, /* 暂存区（侧边对位，车头朝上） */
    { 23U,  6U,   0U,   NAV_ACT_PICK_RAW,     NAV_ACTION_PAUSE_MS, NAV_OFF_RAW2_X,   NAV_OFF_RAW2_Y},   /* 第二批原料区 */
    { 23U, 41U, 180U,   NAV_ACT_PLACE_ROUGH,  NAV_ACTION_PAUSE_MS, NAV_OFF_ROUGH2_X, NAV_OFF_ROUGH2_Y}, /* 第二批粗加工区 */
    { 23U, 41U, 180U,   NAV_ACT_PICK_ROUGH,   0U,                  NAV_OFF_ROUGH2_X, NAV_OFF_ROUGH2_Y}, /* 原地取 */
    {  7U, 26U, 270U,   NAV_ACT_PLACE_STORE,  NAV_ACTION_PAUSE_MS, NAV_OFF_STORE2_X, NAV_OFF_STORE2_Y}, /* 第二批暂存区（侧边对位，车头朝上） */
    { 44U,  3U, 180U,   NAV_ACT_HOME,         NAV_HOME_PAUSE_MS,   NAV_OFF_HOME_X,   NAV_OFF_HOME_Y}    /* 回启停区 1 */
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
    s16 adj_mm;     /* 这一段的额外长度（停靠点绝对偏移投影到本段方向，可正可负） */
} NavRun_t;

#define NAV_MAX_RUNS    64U

static NavRun_t s_runs[NAV_MAX_RUNS];
static u8 s_run_count;
static u8 s_run_idx;
static s16 s_off_x_mm = 0;   /* 当前实际位置相对当前栅格中心的偏移（图右为正） */
static s16 s_off_y_mm = 0;   /* 图下为正 */

static const u8 s_dir_gain_pct[4] =
{
    NAV_DIR_GAIN_PCT_R, NAV_DIR_GAIN_PCT_D, NAV_DIR_GAIN_PCT_L, NAV_DIR_GAIN_PCT_U
};

#if (NAV_USE_STRAFE != 0)
static u8 s_run_delta;   /* 0 前 / 1 右横移 / 2 后 / 3 左横移 */
#endif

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
    NAV_ST_RADAR_SCAN,    /* 启停区1：转135°后舵机2到70°，等雷达扫描 */
    NAV_ST_HOME_FIX,      /* 终点：按步进编码器把车头回正到起步角度 */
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
static s16 s_path_start_heading = 0;   /* 本次路径开始时的 heading，用于判断整段是不是 180 */
static u8  s_after_turn;
static u32 s_pause_tick;
static u8  s_action_wait = 0U;   /* 1 = 正在等外部动作（原料区抓取）完成 */
static u8  s_action_skip = 0U;   /* 1 = 动作做完了，不用再等 pause_ms */
static float s_turn_extra_deg = 0.0f;  /* 下一次 Nav_StartTurn 的额外补偿，度 */
static s16 s_turn_speed_use   = (s16)NAV_TURN_SPEED;  /* 下一次 Nav_StartTurn 用的转速，转过一次就复位 */
static u8  s_qr_ready = 0U;     /* 1 = 已收到二维码内容，二维码位不用等 */
static u8    s_qr_back_ok = 0U;        /* 1 = 扫完码要转回到达时的角度 */
static u8    s_qr_back_started = 0U;   /* 1 = 回转动作已启动 */
static s16   s_qr_back_heading = 0;    /* 到达二维码停稳时的场地角度 */
static u8  s_turn_verify_wait = 0U; /* 1 = 转完后正在等停稳再量一次 */
static u8  s_turn_verify_cnt  = 0U; /* 已经补过几次小修正 */
static u32 s_turn_verify_tick = 0U; /* 开始等待/开始补修正的时刻 */
static float s_turn_verify_yaw = 0.0f; /* 上一次采样的 yaw，用来判断停稳 */
static float s_turn_verify_yaw0 = 0.0f; /* 控制器认为转完那一刻的 yaw（校验基准） */
static u8  s_turn_verify_done_ref  = 0U; /* 当前这一转实际用的基准方式 */
static u8  s_turn_verify_use_gyro = 0U; /* 1 = 这一转用陀螺仪复核；90 度不用 */
static u32 s_turn_verify_start = 0U;   /* 进入“等停稳”的时刻（总超时用） */
static u8  s_radar_phase = 0U;         /* 雷达扫描阶段：0待机 1等舵机到70° 2等扫描 3等舵机回270° */
static u32 s_radar_tick = 0U;
static u32 s_radar_start_tick = 0U;
static u32 s_radar_retry_tick = 0U;
static u8  s_radar_req = 0U;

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
#if (NAV_SKIP_ACTIONS != 0)
#if (RAW_MID_TURN_TEST != 0)
    if (action == NAV_ACT_PICK_RAW)
    {
        s_action_wait = 1U;
        return;
    }
#endif
    (void)action;
    s_action_skip = 1U;      /* 跳过动作和停站时间，直接下一站 */
    return;
#else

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
#endif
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
u8 Nav_ActionIsRaw(void)
{
    if ((s_action_wait == 0U) || (s_stop_idx >= NAV_STOP_COUNT))
    {
        return 0U;
    }

    return (s_route[s_stop_idx].action == NAV_ACT_PICK_RAW) ? 1U : 0U;
}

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
        s_runs[count].adj_mm = 0;
        count++;

        i = (u16)(j - 1U);
    }

    s_run_count = count;
    return 1U;
}

/* 把停靠点的绝对位置偏移投影到当前 A* 路径上（与路径方向无关）：
   取路径里最后一段水平段和最后一段竖直段，分别补 x / y 方向的偏差。
   这样不管有没有障碍绕路，最终都停到 栅格中心 + 停靠点偏移 的物理位置。 */
static void Nav_ApplyStopOffset(const NavStop_t *stop)
{
    u8  i;
    u8  h_idx = 0xFFU;
    u8  v_idx = 0xFFU;
    s16 tx;
    s16 ty;
    s32 dx;
    s32 dy;
    s16 adj;

    for (i = 0U; i < s_run_count; i++)
    {
        s_runs[i].adj_mm = 0;
        if ((s_runs[i].dir == 0U) || (s_runs[i].dir == 2U))
        {
            h_idx = i;
        }
        else
        {
            v_idx = i;
        }
    }

    tx = stop->off_x_mm;
    ty = stop->off_y_mm;
    if (s_start_idx == 1U)
    {
        /* 启停区 2 整条路线相对启停区 1 的 y 偏移（图上方 = y 减小） */
        ty = (s16)(ty - (s16)NAV_ZONE2_QR_EXTRA_MM);
    }

    dx = (s32)tx - (s32)s_off_x_mm;
    dy = (s32)ty - (s32)s_off_y_mm;

    if (h_idx != 0xFFU)
    {
        adj = (s16)((s_runs[h_idx].dir == 0U) ? dx : -dx);
        s_runs[h_idx].adj_mm = adj;
        s_off_x_mm = tx;
    }

    if (v_idx != 0xFFU)
    {
        adj = (s16)((s_runs[v_idx].dir == 1U) ? dy : -dy);
        s_runs[v_idx].adj_mm = adj;
        s_off_y_mm = ty;
    }

    /* 暂存区放完物料离开时（去原料区 / 回启停区都算）：如果因为附近有障碍，
       A* 给出「短距离朝上 -> 水平 -> 竖直」的绕路，例如 23 号障碍时
       「上 3 格 -> 右 -> 上」、19/21 号障碍时「上 2 格 -> 右 -> 下」。
       车在暂存区车头本来就朝上（270°），先走这几格就是放完料先往前窜一小段。
       这里直接把第一段短朝上丢掉，让它原地直接转弯；少掉的那段竖直距离
       补到最后一段竖直段上（同为朝上就加长，朝下就缩短），保证最终停靠点不变。 */
    if ((s_stop_idx > 0U) &&
        (s_route[s_stop_idx - 1U].action == NAV_ACT_PLACE_STORE) &&
        ((stop->action == NAV_ACT_PICK_RAW) || (stop->action == NAV_ACT_HOME)) &&
        (s_run_count == 3U) &&
        (s_runs[0].dir == 3U) &&
        ((s_runs[1].dir == 0U) || (s_runs[1].dir == 2U)) &&
        ((s_runs[2].dir != 3U) || (s_runs[0].steps < s_runs[2].steps)))
    {
        s32 skip_mm = (s32)s_runs[0].steps * (s32)NAV_CELL_MM;

        s_runs[0] = s_runs[1];
        s_runs[1] = s_runs[2];
        if (s_runs[1].dir == 3U)
        {
            s_runs[1].adj_mm = (s16)((s32)s_runs[1].adj_mm + skip_mm);
        }
        else if (s_runs[1].dir == 1U)
        {
            s_runs[1].adj_mm = (s16)((s32)s_runs[1].adj_mm - skip_mm);
        }
        s_run_count = 2U;
    }
}

/* 场地朝向（0=图右，90=图下，180=图左，270=图上，顺时针为正）
   换算成陀螺仪绝对角度（逆时针为正）。
   开机时车头朝 NAV_START_HEADING，对应 yaw = s_yaw_ref；
   场地朝向往顺时针转 1 度，yaw 就减 1 度。 */
static float Nav_HeadingToYaw(s16 heading)
{
    return s_yaw_ref - (float)((s16)heading - s_start_heading);
}

/* 对外给视觉对位用：把场地朝向换算成 IMU 的绝对 yaw。
   还没记到绝对基准时退回当前车头角度。 */
float Nav_FieldYaw(s16 heading)
{
    if (s_yaw_ref_ok == 0U)
    {
        return CarPID_GetYaw();
    }
    return Nav_HeadingToYaw(heading);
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


/* 转弯总流程（当前 CAR_PID_TURN_USE_ENCODER=1, NAV_TURN_GYRO_MIN_DEG=1000）：
   1) 目标 heading 与当前 heading 差 d，delta = -d（航向顺时针为正，yaw 逆时针为正）；
   2) 所有转弯 s_turn_verify_use_gyro=0，delta 用名义相对角度，不读绝对基准；
   3) CarPID_TurnAngleExtra -> X42S 位置模式固定弧长；extra 补偿在编码器模式下被忽略；
   4) WAIT_TURN 等 CarPID_DONE；编码器转完后由 CarPID 内部做 IMU 闭环修正，Nav 不再复核；
   5) 下一段直行再由 s_yaw_pid 把绝对航向拉回（死区 0.5 度）。
   陀螺仪复核分支（s_turn_verify_use_gyro=1）目前不会进入，保留给调试用。 */
static void Nav_StartTurn(s16 target, u8 after)
{
    s16 d;
    float extra = s_turn_extra_deg;
    s16   speed = s_turn_speed_use;
    float delta;
    float mag;
    u8    done_ref;

    s_turn_extra_deg = 0.0f;
    s_turn_speed_use = (s16)NAV_TURN_SPEED;

    /* 新一轮转弯：校验状态清零，等这次转完再量 */
    s_turn_verify_wait = 0U;
    s_turn_verify_cnt  = 0U;

    d = (s16)target - (s16)s_heading;
    while (d > 180)  { d -= 360; }
    while (d < -180) { d += 360; }

    if ((d >= -(s16)NAV_TURN_TOL) && (d <= (s16)NAV_TURN_TOL))
    {
        s_heading = target;
        Nav_SetState(after);
        return;
    }

    delta = (float)(-d);

    /* 转弯默认编码器主导：按名义相对角度转；
       NAV_TURN_GYRO_MIN_DEG 设 1000 时所有转弯都不用陀螺仪。 */
    mag = (delta > 0.0f) ? delta : -delta;
    s_turn_verify_use_gyro = (mag > NAV_TURN_GYRO_MIN_DEG) ? 1U : 0U;
    done_ref = (s_turn_verify_use_gyro != 0U) ? 0U : 1U;
    s_turn_verify_done_ref = done_ref;

    /* 只用相对角度：绝对航向会被陀螺仪晃动/漂移带偏，
       所以这里不拿 df 改转角；每次转弯都相对当前车头的名义角度。
       NAV_TURN_GYRO_MIN_DEG=1000 时 done_ref=1，本分支不执行；
       保留它只是给以后需要陀螺仪复核的场合。 */
    if ((done_ref == 0U) && (s_yaw_ref_ok != 0U))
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
#if (CAR_PID_TURN_USE_ENCODER == 0)
        extra += NAV_CW_TURN_TRIM_DEG * ((-delta) / 90.0f);
#endif
    }

    /* 启停区 2 的顺时针转弯实测比启停区 1 更偏多，再单独少转一点。 */
    if ((s_start_idx == 1U) && (delta < 0.0f))
    {
        extra -= NAV_ZONE2_CW_EXTRA_DEG;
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
    s_off_x_mm       = 0;
    s_off_y_mm       = 0;
    s_pending_heading = 0U;
    s_after_turn     = 0U;
    s_turn_speed_use = (s16)NAV_TURN_SPEED;
    s_qr_back_ok      = 0U;
    s_qr_back_started = 0U;
    s_turn_verify_done_ref  = 0U;
    s_radar_phase           = 0U;
    s_radar_tick            = 0U;
    s_radar_start_tick      = 0U;
    s_radar_retry_tick      = 0U;
    s_radar_req             = 0U;

    /* 开机基准：这一刻车头朝 NAV_START_HEADING，记下对应绝对 yaw。 */
    s_yaw_ref_ok = 0U;
    if (CarPID_YawReady() != 0U)
    {
        s_yaw_ref    = CarPID_GetYaw();
        s_yaw_ref_ok = 1U;
    }

    Nav_SetState(NAV_ST_DIAG);
}

void Nav_SetHeading(s16 heading)
{
    while (heading < 0)
    {
        heading += 360;
    }
    heading = (s16)(heading % 360);
    s_heading = heading;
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
    /* 转弯后不再把当前车头锚成绝对基准；基准保持开机时的绝对航向。 */

    Nav_SetState(s_after_turn);
}


void Nav_Task(void)
{
    CarPIDState_t cs;
    const NavStop_t *stop;
    u16 dist;
    s16 target;
    u8  move_ok;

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
                    /* 起步斜走完成：记下此时左右轮差，作为终点回正车头的基准 */
                    CarPID_HomeMark();

                    {
                        /* 斜走之后先去雷达扫描位：
                           启停区1：逆时针 135°；启停区2：逆时针 45°。
                           场地 heading 顺时针为正，逆时针转角要减。 */
                        s16 scan_turn = (s_start_idx == 0U)
                                      ? (s16)NAV_ZONE1_SCAN_TURN_DEG
                                      : (s16)NAV_ZONE2_SCAN_TURN_DEG;
                        s16 scan_h = (s16)(s_heading - scan_turn);
                        while (scan_h < 0)   { scan_h = (s16)(scan_h + 360); }
                        while (scan_h >= 360){ scan_h = (s16)(scan_h - 360); }
                        if (s_start_idx == 0U)
                        {
                            s_turn_extra_deg = 0.0f;
                        }
                        else
                        {
                            s_turn_extra_deg = (float)NAV_ZONE2_SCAN_EXTRA_DEG
                                             * 90.0f / (float)NAV_ZONE2_SCAN_TURN_DEG;
                        }
                        Nav_StartTurn(scan_h, NAV_ST_RADAR_SCAN);
                    }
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
            /* 绝对航向基准默认不在站点重新锚定，避免把上一转误差吃进基准。
               例外：粗加工区/暂存区视觉对位完成——对位后的车头就是新的绝对角度。 */
            if ((s_yaw_ref_ok != 0U) &&
                (CarPID_GetState() != CARPID_RUNNING) &&
                (s_stop_idx > 0U) &&
                (s_route[s_stop_idx - 1U].action == NAV_ACT_PLACE_ROUGH))
            {
                s_yaw_ref = CarPID_GetYaw()
                          + (float)((s16)s_heading - s_start_heading);
            }

            s_path_start_heading = s_heading;

            if ((s_cx == stop->cx) && (s_cy == stop->cy))
            {
                /* 已经在这个点（比如粗加工区放下后原地取），不用再走 */
                s_run_count = 0U;
                s_run_idx   = 0U;
                Nav_SetState(NAV_ST_FACE);
            }
            else if (((stop->action == NAV_ACT_PICK_RAW) &&
                      (s_stop_idx > 0U) &&
                      (s_route[s_stop_idx - 1U].action == NAV_ACT_PLACE_STORE) &&
                      (s_cx == 7U) && (s_cy == 26U) &&
                      (stop->cx == 23U) && (stop->cy == 6U) &&
                      (Nav_IsRadarBlocked(24U, 24U) != 0U)))
            {
                /* 12 号（场地中心）有障碍时，暂存区 -> 原料区固定走：
                   车头朝右直行 23 -> 24，再转弯向下经 15 到原料区 14。
                   对应栅格路径：先向上 20 格，再向右 16 格。
                   只有这条路径上的格子都没被其他障碍封住才强制使用。 */
                u8 ti;
                u8 path_ok = 1U;

                for (ti = 6U; ti <= 26U; ti++)
                {
                    if (Nav_IsBlocked(7U, ti) != 0U)
                    {
                        path_ok = 0U;
                        break;
                    }
                }
                if (path_ok != 0U)
                {
                    for (ti = 7U; ti <= 23U; ti++)
                    {
                        if (Nav_IsBlocked(ti, 6U) != 0U)
                        {
                            path_ok = 0U;
                            break;
                        }
                    }
                }

                if (path_ok != 0U)
                {
                    s_run_count = 2U;
                    s_runs[0].dir = 3U;
                    s_runs[0].steps = 20U;
                    s_runs[0].ex = 7U;
                    s_runs[0].ey = 6U;
                    s_runs[0].adj_mm = 0;
                    s_runs[1].dir = 0U;
                    s_runs[1].steps = 16U;
                    s_runs[1].ex = 23U;
                    s_runs[1].ey = 6U;
                    s_runs[1].adj_mm = 0;
                    Nav_ApplyStopOffset(stop);
                    s_run_idx = 0U;
                    Nav_SetState(NAV_ST_TURN_RUN);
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
                    Nav_ApplyStopOffset(stop);
                    s_run_idx = 0U;
                    Nav_SetState(NAV_ST_TURN_RUN);
                }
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
                Nav_ApplyStopOffset(stop);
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
#if (NAV_USE_STRAFE != 0)
                /* 不转到行进方向：保持车头，按差值直走/倒车/横移 */
                s_run_delta = (u8)(((s_runs[s_run_idx].dir + 4U) -
                                    (u8)(s_heading / 90)) & 3U);
                (void)target;
                Nav_SetState(NAV_ST_DRIVE);
#else
                target = (s16)(s_runs[s_run_idx].dir * 90U);

                /* 暂存区放完物料后第一段：暂存区视觉对位可能把车头转歪，
                   而导航 heading 还记着停靠朝向，原来会因为“角度一样”直接跳过
                   转弯，沿歪掉的车头开出去（例如本该 23→24→15，却走 17→12→13）。
                   这里用放料前的绝对航向基准核对一次实际 yaw，偏差明显就先把车头
                   转回规划方向，再走第一段。 */
                if ((s_run_idx == 0U) && (s_stop_idx > 0U) &&
                    (s_route[s_stop_idx - 1U].action == NAV_ACT_PLACE_STORE) &&
                    (s_yaw_ref_ok != 0U))
                {
                    float df = Nav_HeadingToYaw(target) - CarPID_GetYaw();
                    while (df > 180.0f)  { df -= 360.0f; }
                    while (df < -180.0f) { df += 360.0f; }
                    if (((df > 15.0f) && (df < 135.0f)) ||
                        ((df < -15.0f) && (df > -135.0f)))
                    {
                        s16 hcur = (s16)(target + (s16)df);
                        while (hcur < 0)    { hcur = (s16)(hcur + 360); }
                        while (hcur >= 360) { hcur = (s16)(hcur - 360); }
                        s_heading = hcur;
                    }
                }

                /* 原料区抓完后的第一次转向单独补偿；其他转弯保持默认 */
                s_turn_extra_deg = 0.0f;
                if ((s_run_idx == 0U) && (s_stop_idx > 0U) &&
                    (s_route[s_stop_idx - 1U].action == NAV_ACT_PICK_RAW))
                {
                    s_turn_extra_deg = NAV_RAW_LEAVE_TRIM_DEG;
                    s_turn_speed_use = (s16)NAV_TURN_SPEED_RAW_LEAVE;
                }
                /* 启停区 2 的第一脚：同样是顺时针 90 度，一样的补偿 */
                /* 原料区 -> 粗加工区绕 12 号障碍（右17格 -> 下35格 -> 左17格）：
                   向下走完转第一脚（右 -> 下）度数偏多，单独少转一点。 */
                else if ((s_run_idx == 1U) &&
                         (stop->action == NAV_ACT_PLACE_ROUGH) &&
                         (s_stop_idx > 0U) &&
                         (s_route[s_stop_idx - 1U].action == NAV_ACT_PICK_RAW) &&
                         (s_run_count == 3U) &&
                         (s_runs[0].dir == 0U) && (s_runs[1].dir == 1U) && (s_runs[2].dir == 2U))
                {
                    s_turn_extra_deg = NAV_RAW_ROUGH_DETOUR_TURN_TRIM_DEG;
                }
                else if ((s_run_idx == 0U) && (s_stop_idx == 0U) &&
                         (s_start_idx == 1U))
                {
                    s_turn_extra_deg = NAV_ZONE2_FIRST_TRIM_DEG;
                }
                /* 二维码 -> 原料区：第一段结束、转入第二段那一下转弯单独少转一点 */
                else if ((s_stop_idx == 1U) && (s_run_idx == 1U))
                {
                    s_turn_extra_deg = NAV_QR_RAW_2ND_TURN_TRIM_DEG;
                }
                /* 第一轮暂存区 -> 原料区（无绕路：先向上再右转）那一下 90° 转弯少转 0.7° */
                else if ((s_run_idx == 1U) &&
                         (stop->action == NAV_ACT_PICK_RAW) &&
                         (s_stop_idx > 0U) &&
                         (s_route[s_stop_idx - 1U].action == NAV_ACT_PLACE_STORE) &&
                         (s_run_count == 2U) &&
                         (s_runs[0].dir == 3U) && (s_runs[1].dir == 0U))
                {
                    s_turn_extra_deg = NAV_STORE_RAW_TURN_TRIM_DEG;
                }

                Nav_StartTurn(target, NAV_ST_DRIVE);
#endif
            }
            break;

        case NAV_ST_WAIT_TURN:
            if (cs == CARPID_DONE)
            {
                float e;
                float ynow;
                float dy;

                /* 90 度转弯不用陀螺仪：CarPID 转完直接收尾，不采 yaw */
                /* 当前配置恒为 0：Nav 不做陀螺仪复核；闭环修正在 CarPID 内部完成。 */
                if (s_turn_verify_use_gyro == 0U)
                {
                    Nav_FinishTurn();
                    break;
                }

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
                if ((s_turn_verify_use_gyro != 0U) &&
                    (s_turn_verify_cnt < NAV_TURN_VERIFY_MAX) &&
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

                /* 所有直线段统一按 50mm/格 × 增益，回启停区也一样 */
                dist = (u16)(((u32)dist * NAV_DIST_GAIN_PCT) / 100U);

                /* 按世界方向的比例补偿（与路径无关） */
                if (s_runs[s_run_idx].dir < 4U)
                {
                    dist = (u16)(((u32)dist * s_dir_gain_pct[s_runs[s_run_idx].dir]) / 100U);
                }

                /* 停靠点绝对偏移投影到本段：任何绕路路径最终都停到同一物理点 */
                {
                    s32 dist_s = (s32)dist + (s32)s_runs[s_run_idx].adj_mm;

                    /* 启停区2 第二轮暂存区回启停区2：前两段单独补长。
                       现场看到的是 180° 后第一段向左、第二段向下；
                       代码/地图方向分别是 下(dir=1) 和 右(dir=0)。 */
                    if ((s_start_idx == 1U) && (stop->action == NAV_ACT_HOME))
                    {
                        if (s_runs[s_run_idx].dir == 1U)
                        {
                            dist_s += NAV_ZONE2_HOME_LEFT_EXTRA_MM;
                        }
                        else if (s_runs[s_run_idx].dir == 0U)
                        {
                            dist_s += NAV_ZONE2_HOME_DOWN_EXTRA_MM;
                        }
                    }

                    /* 粗加工区 -> 暂存区绕路（例如 21 号有障碍）时，第一段朝上走
                       （现场看向右）会因为后面的短竖直段偏移补偿被截短而少走一点，
                       第一段单独补 25mm。 */
                    if ((s_run_idx == 0U) &&
                        (stop->action == NAV_ACT_PLACE_STORE) &&
                        (s_stop_idx > 0U) &&
                        (s_route[s_stop_idx - 1U].action == NAV_ACT_PICK_ROUGH) &&
                        (s_runs[s_run_idx].dir == 3U))
                    {
                        dist_s += NAV_ROUGH_STORE_FIRST_EXTRA_MM;
                    }

                    /* 原料区 -> 粗加工区遇到 12 号障碍绕路时，A* 路径是
                       「右 17 格 -> 下 35 格 -> 左 17 格」，现场看到的是
                       「向下 -> 向左 -> 向上」，中间向左这一段略短，单独补长。 */
                    if ((stop->action == NAV_ACT_PLACE_ROUGH) &&
                        (s_stop_idx > 0U) &&
                        (s_route[s_stop_idx - 1U].action == NAV_ACT_PICK_RAW) &&
                        (s_run_count == 3U) &&
                        (s_runs[0].dir == 0U) && (s_runs[1].dir == 1U) && (s_runs[2].dir == 2U) &&
                        (s_run_idx == 1U))
                    {
                        dist_s += NAV_RAW_ROUGH_LEFT_EXTRA_MM;
                    }

                    if (dist_s < 1) { dist_s = 1; }
                    if (dist_s > 65000) { dist_s = 65000; }
                    dist = (u16)dist_s;
                }

#if (NAV_USE_STRAFE != 0)
                if ((s_run_delta == 1U) || (s_run_delta == 3U))
                {
                    dist = (u16)(((u32)dist * NAV_STRAFE_GAIN_PCT) / 100U);
                }
#endif

#if (NAV_STRAIGHT_USE_ABS != 0)
                if (s_yaw_ref_ok != 0U)
                {
#if (NAV_USE_STRAFE != 0)
                    float ty = Nav_HeadingToYaw((s16)s_heading);
#else
                    float ty = Nav_HeadingToYaw((s16)(s_runs[s_run_idx].dir * 90U));
#endif
                    float df = ty - CarPID_GetYaw();

                    while (df > 180.0f)  { df -= 360.0f; }
                    while (df < -180.0f) { df += 360.0f; }

                    /* 只在不打架的时候锁绝对航向；差太多就别硬拽，
                       按当前车头直行，避免整段路乱拐。 */
                    if ((df <= NAV_YAW_ANCHOR_TOL) && (df >= -NAV_YAW_ANCHOR_TOL))
                    {
                        if ((df > NAV_STRAIGHT_YAW_DEADBAND_DEG) ||
                            (df < -NAV_STRAIGHT_YAW_DEADBAND_DEG))
                        {
                            /* 取最近的等价角度，否则会差 360 度、多转一圈 */
                            CarPID_SetNextYawTarget(CarPID_GetYaw() + df);
                        }
                        else
                        {
                            /* 小偏差保持当前车头，不在直线起步时猛拽一下 */
                            CarPID_SetNextYawTarget(CarPID_GetYaw());
                        }
                    }
                }
#endif


#if (NAV_USE_STRAFE != 0)
                if (s_run_delta == 1U)
                {
                    move_ok = CarPID_StrafeDistance(((s32)dist * NAV_STRAFE_SIGN),
                                                    (s16)NAV_STRAFE_SPEED);
                }
                else if (s_run_delta == 3U)
                {
                    move_ok = CarPID_StrafeDistance(-((s32)dist * NAV_STRAFE_SIGN),
                                                    (s16)NAV_STRAFE_SPEED);
                }
                else if (s_run_delta == 2U)
                {
                    move_ok = CarPID_DriveDistance(-(s32)dist, (s16)NAV_BACK_SPEED);
                }
                else
                {
                    move_ok = CarPID_DriveDistance((s32)dist, NAV_LINE_SPEED);
                }
#else
                move_ok = CarPID_DriveDistance((s32)dist, NAV_LINE_SPEED);
#endif
                if (move_ok == 0U)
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
                /* 所有停靠点统一转到停靠朝向。
                   暂存区朝向是 270°（车头朝上，侧边机械臂对暂存区）：
                   从粗加工区走近路 10-19-20-21-22 时最后一段本来就是朝上，
                   不会多转；万一路径绕远、最后一段方向不同，也会转到 270°。 */
#if (NAV_USE_STRAFE == 0)
                /* 启停区2：进二维码位时先记下当前车头，扫完码要转回这个角度 */
                if ((s_start_idx == 1U) && (stop->action == NAV_ACT_QR))
                {
                    s_qr_back_heading = s_heading;
                    s_qr_back_ok      = 1U;
                }
#endif
                s_turn_extra_deg = 0.0f;
                {
                    s16 total = (s16)stop->heading - s_path_start_heading;

                    while (total > 180)  { total -= 360; }
                    while (total < -180) { total += 360; }

                    if ((total > 135) || (total < -135))
                    {
                        s_turn_extra_deg = NAV_TURN_180_TRIM_DEG;
                    }
                }
                Nav_StartTurn(stop->heading, NAV_ST_PAUSE);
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

                /* 终点回启停区：用左右轮差把车头回正到起步角度 */
                if (stop->action == NAV_ACT_HOME)
                {
                    float hd = CarPID_HomeTurnDeg();

                    if ((hd > 0.3f) || (hd < -0.3f))
                    {
                        if ((hd < 30.0f) && (hd > -30.0f) &&
                            (CarPID_TurnAngle(hd, (s16)NAV_HOME_FIX_SPEED) != 0U))
                        {
                            Nav_SetState(NAV_ST_HOME_FIX);
                            break;
                        }
                    }
                }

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
                /* 按“到达时的场地 heading”和当前 heading 的差值来转回。
                   不能直接拿记录的 yaw 差值：去程面向二维码是顺时针，
                   目标里已经少转了（顺/逆时针补偿不同），用 yaw 差值
                   原路返回会把这部分少转吃掉，回正就会偏少。 */
                s16 dh = (s16)s_qr_back_heading - (s16)s_heading;
                float d;
                float mag;
                float cancel = 0.0f;

                while (dh > 180)  { dh -= 360; }
                while (dh < -180) { dh += 360; }
                d = (float)(-dh);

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
#if (CAR_PID_TURN_USE_ENCODER == 0)
                mag = (d > 0.0f) ? d : -d;
                if (mag > 135.0f)     { cancel = -CAR_PID_TURN_TRIM_BIG_DEG; }
                else if (mag > 10.0f) { cancel = -CAR_PID_TURN_TRIM_DEG; }
#else
                (void)mag;
                cancel = (d < 0.0f) ? (-NAV_ZONE2_CW_EXTRA_DEG) : 0.0f;
#endif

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

        case NAV_ST_RADAR_SCAN:
            /* 启停区1/2 雷达扫描流程：舵机2转 70°(扫描位) -> 等扫描 ->
               转 270°(收回) -> 转回正常行进朝向（区1:顺45°，区2:顺135°）继续导航。
               雷达扫描代码以后接在这里（把 phase 2 的固定等待换成扫描完成判断）。 */
            if (s_radar_phase == 0U)
            {
                Servo_SetAngle(SERVO_2, NAV_RADAR_SCAN_SERVO_DEG);
                s_radar_tick  = Tick_Get();
                s_radar_phase = 1U;
            }
            else if (s_radar_phase == 1U)
            {
                if (Tick_Elapsed(s_radar_tick) >= NAV_RADAR_SERVO_WAIT_MS)
                {
                    s_radar_start_tick = Tick_Get();
                    s_radar_retry_tick = s_radar_start_tick;
                    s_radar_req        = 0U;
                    s_radar_phase      = 2U;    /* 开始请求雷达扫描并等结果 */
                }
            }
            else if (s_radar_phase == 2U)
            {
                u8 finished = 0U;

#if (RADAR_APP_ENABLE != 0)
                if (s_radar_req == 0U)
                {
                    /* 雷达还没 READY：每 200ms 重试一次请求，直到超时 */
                    if (Tick_Elapsed(s_radar_retry_tick) >= 200U)
                    {
                        s_radar_retry_tick = Tick_Get();
                        if (Radar_AppRequestScan() != 0U)
                        {
                            s_radar_req = 1U;
                            /* 从请求真正被接受开始算扫描超时，给 14 圈留完整时间 */
                            s_radar_start_tick = Tick_Get();
                        }
                    }
                }
                else if (Radar_AppScanFinished() != 0U)
                {
                    finished = 1U;
                }
#else
                finished = (Tick_Elapsed(s_radar_start_tick) >= NAV_RADAR_SCAN_MS) ? 1U : 0U;
#endif
                if ((finished != 0U) ||
                    (Tick_Elapsed(s_radar_start_tick) >= NAV_RADAR_SCAN_MS))
                {
#if (RADAR_APP_ENABLE != 0)
                    if (finished == 0U)
                    {
                        Radar_AppScanAbort();
                    }
#endif
                    /* 扫描完成或超时：舵机2收回 270° */
                    Servo_SetAngle(SERVO_2, NAV_RADAR_STOW_SERVO_DEG);
                    s_radar_tick  = Tick_Get();
                    s_radar_phase = 3U;
                }
            }
            else
            {
                if (Tick_Elapsed(s_radar_tick) >= NAV_RADAR_SERVO_WAIT_MS)
                {
                    s16 ret_turn = (s_start_idx == 0U)
                                 ? (s16)NAV_ZONE1_RETURN_TURN_DEG
                                 : (s16)NAV_ZONE2_RETURN_TURN_DEG;
                    float ret_extra = (s_start_idx == 0U)
                                    ? (float)NAV_SCAN_RETURN_EXTRA_DEG
                                    : (float)NAV_ZONE2_RETURN_EXTRA_DEG;
                    float trim_scale;
                    s16 back_h = (s16)(s_heading + ret_turn);
                    while (back_h >= 360) { back_h = (s16)(back_h - 360); }
                    while (back_h < 0)    { back_h = (s16)(back_h + 360); }
                    s_radar_phase = 0U;
                    /* 扫描完转回正常行进朝向（启停区1顺时针45°、启停区2顺时针135°），
                       然后继续正常导航（去二维码 -> 完整批次）。
                       CarPID 内部对小于 90° 的转弯会按角度比例缩放补偿，
                       这里把实际要多转的角度换算成传给 CarPID 的补偿量。 */
                    trim_scale = (ret_turn < 90) ? ((float)ret_turn / 90.0f) : 1.0f;
                    if (trim_scale < 0.01f) { trim_scale = 0.01f; }
                    s_turn_extra_deg = ret_extra / trim_scale;
                    Nav_StartTurn(back_h, NAV_ST_PLAN);
                }
            }
            break;

        case NAV_ST_HOME_FIX:
            if (cs == CARPID_DONE)
            {
                s_stop_idx++;
                Nav_SetState(NAV_ST_PLAN);
            }
            else if ((cs == CARPID_TIMEOUT) ||
                     (cs == CARPID_ERROR) ||
                     (cs == CARPID_ABORTED))
            {
                /* 收尾回正失败也直接结束，不把整条路线判错 */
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
        case NAV_ST_QR_BACK:    return "BACK";
        case NAV_ST_RADAR_SCAN: return "SCAN";
        case NAV_ST_HOME_FIX:   return "HOME";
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
