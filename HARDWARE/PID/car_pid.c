#include "car_pid.h"
#include "pid.h"
#include "pwm.h"
#include "mecanum.h"
#include "wheel_encoder.h"
#include "wheel_x42s.h"     /* 底盘四个 X42S 步进 */
#include "app_config.h"
#include "mecanum_move.h"    /* Motion_Abort()：两套运动控制不能同时跑 */
#include "imu.h"             /* IMU_GetYaw() / IMU_IsReady() */
#include "tick.h"

//////////////////////////////////////////////////////////////////////////////////
// 麦轮小车 PID 运动控制状态机
//
// 用法、yaw 正方向、调参入口全在 car_pid.h 的文件头里，这里只说实现。
//
// 一次控制周期（10ms）：
//   1) CarPID_ReadWheels()  读 X42S 编码器，算每个轮子 mm/s 和平均里程
//   2) 外环                距离 PID（mm -> mm/s）；直行时航向 PID（度 -> 差速 mm/s）
//   3) CarPID_Output()     前向速度 + 差速 -> Mecanum_Mix -> 四个轮子目标 mm/s
//   4) 驱动层              X42S 内部用自己的电机编码器做速度/位置闭环
//
// 【分层关系】
//   任务层 nav_route.c：A* 路径 + 站点动作状态机，只发目标距离/航向/转角，不是 PID。
//   底盘层 car_pid.c ：距离环 s_dist_pid + 直行航向环 s_yaw_pid（+ 横向偏差补偿）。
//   驱动层 X42S     ：速度模式内部速度闭环；位置模式内部位置闭环（转弯用）。
//
// 【s_wheel_pid 是死代码】
//   下面仍保留 s_wheel_pid[4] 和 CAR_PID_WHEEL_*，那是以前 TB6612 直流电机版本的
//   软件轮速环。现在 X42S 驱动器自己闭速度环，CarPID_Output() 直接把目标 mm/s
//   发给驱动器，CPU 不再跑轮速 PID——调 CAR_PID_WHEEL_* 不会有效果。
//
// 【转弯：编码器前馈 + IMU 闭环修正】
//   编码器位置模式先快速转大部分角度；停稳后 s_turn_closed_pid 用 IMU yaw
//   修正最后几度（目标 = 转弯开始 yaw + 指令角，是相对角，重启不受影响）。
//   大角度才修，视觉小角度仍靠摄像头下一轮迭代；s_turn_pid 只用于纯陀螺仪转弯。
//
// 单位约定：距离 mm，角度 度，速度 mm/s。
//////////////////////////////////////////////////////////////////////////////////

#define CAR_MODE_NONE   0U
#define CAR_MODE_DIST   1U
#define CAR_MODE_TURN   2U

/* 斜着走 45° 的换算常数：cos45° = sin45° = 1/√2。
   编码器四轮平均只反映前进方向 vx 的投影，斜着走时乘 1/0.7071 才是沿斜线的路程；
   反过来说，距离环输出的速度也是沿斜线的，输出时再乘回 0.7071 拆成 vx / vy。 */
#define CAR_PID_DIAG_SCALE   0.70710678f

/* 斜走时 vy 的实际方向系数。
   实车验证：DIAG_SIDE_RIGHT = 0 时车往右前方斜走，说明 +vy 对应车头右侧，
   和 s_diag_side 的约定正好相反，所以这里取 +1：
   CarPID_DriveDiagonal(..., right=1) = 右前方斜走，right=0 = 左前方斜走。 */
#define CAR_PID_DIAG_VY_SIGN (+1.0f)


/*===================== 内部状态 =====================*/
static CarPIDState_t s_state = CARPID_IDLE;
static u8   s_mode = CAR_MODE_NONE;

/* 斜走方向：0 = 普通直走；+1 = 右前方 45°；-1 = 左前方 45° */
static s8    s_diag_side = 0;

/* 横移方向：0 = 不横移；+1 = 向右平移；-1 = 向左平移（车头朝向不变） */
static s8    s_strafe_side = 0;

/* 定距 */
static s32   s_target_mm       = 0;         /* 对外报的目标距离，带符号 */
static float s_target_abs_mm   = 0.0f;      /* 目标距离绝对值 */
static s8    s_dir             = 1;         /* +1 前进 / -1 后退 */
static float s_cruise          = 0.0f;      /* 巡航速度 mm/s */
static float s_traveled_mm     = 0.0f;      /* 本次动作已经走了多少 mm，>= 0 */
static float s_remain_mm       = 0.0f;      /* 还差多少 mm，>= 0 */

/* 软启动：上一次控制周期实际给出去的前进速度，用来限制加速度 */
static float s_v_ramp          = 0.0f;

/* 横向偏移估计（mm，车往左偏为正）。由"航向误差 × 前进速度"积分出来，
   喂给航向环把车拉回直线。每次动作开始时清零，所以每一段都是
   相对这一段自己的直线来算，不会把上一段的偏差带过来 */
static float s_cross_mm        = 0.0f;

/* 定角 */
static float s_turn_target_abs = 0.0f;      /* 目标绝对 yaw（连续值，不折返） */
static float s_target_yaw_display = 0.0f;   /* 对外显示的目标相对角度 */
static float s_remain_yaw      = 0.0f;      /* 还差多少度，带符号 */
static float s_turn_trim_deg   = 0.0f;      /* 本次转弯加在目标上的补偿，带符号 */
static float s_turn_tol_use   = CAR_PID_TURN_TOL_DEG;          /* 本次转弯的到位容差 */
static float s_turn_final_tol_use = CAR_PID_TURN_FINAL_TOL_DEG; /* 停稳后的最终容差 */
static float s_turn_min_err_use   = CAR_PID_TURN_MIN_ERR_DEG;   /* 还差这么多就保底给速度 */
static float s_turn_err_final  = 0.0f;      /* 上一次转弯相对指令角度的真实残差 */
static float s_yaw_rate        = 0.0f;      /* 滤波后的角速度，度/秒 */
static u8    s_turn_settle    = 0U;   /* 0=正常，1=刹住等稳定，2=修正残留 */
static u32   s_turn_settle_ms = 0U;   /* 开始刹住的时刻 */
static float s_turn_cmd      = 0.0f;  /* 上一次输出的转弯差速，做加速斜坡用 */
static float s_yaw_cmd       = 0.0f;  /* 上一次直行航向差速，做斜坡用 */
static float s_yaw_target_ramp = 0.0f;  /* 航向目标渐变值 */

/* 转弯融合：轮编码器算出来的转角 */
static float s_turn_wheel_base_mm = 0.0f;   /* 转弯开始时的轮子里程基准 */
static float s_turn_wheel_yaw0    = 0.0f;   /* 转弯开始时的陀螺仪 yaw */
static float s_turn_wheel_deg     = 0.0f;   /* 本次转弯轮式转角（度） */
static u8    s_turn_wheel_ok      = 0U;     /* 1 = 本次转弯基准有效 */
/* 终点车头基准：起步斜走完成时的左右轮差 */
static float s_home_wheel_diff = 0.0f;
static u8    s_home_diff_ok = 0U;

#if (CAR_PID_TURN_USE_ENCODER != 0)
static u8    s_turn_enc_phase = 0U;   /* 0 空闲；1 粗转中；2 停稳等待 */
static u32   s_turn_enc_wait_ms = 0U;
#if (CAR_PID_TURN_ENC_GYRO_LEARN != 0)
static float s_turn_enc_yaw0 = 0.0f;      /* 本次转弯开始时的 yaw */
static float s_turn_enc_cmd_deg = 0.0f;   /* 本次指令转角 */
static float s_turn_enc_scale = CAR_PID_TURN_ENC_SCALE_INIT;     /* 普通转弯弧长比例 */
static float s_turn_enc_scale_big = CAR_PID_TURN_ENC_SCALE_BIG_INIT; /* >=135 度转弯弧长比例 */
#endif
#endif

/* 编码器基准 / 轮速 */
static s32   s_base_count[MOTOR_COUNT];     /* 动作开始时四个轮子的计数 */
static s32   s_prev_count[MOTOR_COUNT];     /* 上一次控制周期读到的计数 */
static float s_speed_filt[MOTOR_COUNT];     /* 滤波后的轮速，mm/s */
static u8    s_speed_init[MOTOR_COUNT];     /* 1 = 滤波器已经有初值 */

/* yaw */
static float s_yaw_cont      = 0.0f;        /* 连续 yaw（已乘 CAR_PID_YAW_SIGN） */
static float s_yaw_last_raw  = 0.0f;        /* 上一次 IMU 原始 yaw，用来展开 */
static float s_yaw_start     = 0.0f;        /* 动作开始时的 yaw_cont */
static float s_yaw_target    = 0.0f;        /* 直行时保持的航向 */
static float s_prev_yaw      = 0.0f;        /* 上一个控制周期的 yaw，算角速度 */
static u8    s_yaw_inited    = 0U;          /* 1 = s_yaw_cont 已经初始化 */
static u8    s_yaw_ok        = 0U;          /* 1 = IMU 正常且融合已稳定 */
static u8    s_next_yaw_valid = 0U;      /* 1 = 下一次启动用指定的目标航向 */
static float s_next_yaw       = 0.0f;    /* 指定的目标航向（绝对 yaw） */

/* 时间 */
static u32   s_start_ms      = 0U;          /* 动作开始时刻 */
static u32   s_last_ctrl_ms  = 0U;          /* 上一次控制周期时刻 */
static u32   s_elapsed_ms    = 0U;          /* 本次动作已经跑了多久 */

/* PID 实例 */
static PID_t s_wheel_pid[MOTOR_COUNT];      /* 旧 TB6612 轮速环，X42S 版本未使用（死代码） */
static PID_t s_dist_pid;                    /* 距离外环：剩余距离 -> 前向 mm/s（直行） */
static PID_t s_yaw_pid;                     /* 直行航向环：yaw 误差 -> 差速 mm/s */
static PID_t s_turn_pid;                    /* 陀螺仪转弯环；编码器位置模式不走这里 */
#if ((CAR_PID_TURN_USE_ENCODER != 0) && (CAR_PID_TURN_CLOSED_ENABLE != 0))
static PID_t s_turn_closed_pid;             /* 编码器转弯后的 IMU 角度修正环 */
static u8    s_turn_closed_rounds = 0U;
static u32   s_turn_closed_start_ms = 0U;
static u32   s_turn_closed_wait_ms = 0U;
static float s_turn_closed_last_yaw = 0.0f;
static float s_turn_closed_rate = 0.0f;
#endif

/*===================== 小工具 =====================*/
static float CarPID_AbsF(float v)
{
    return (v < 0.0f) ? -v : v;
}

/* 把角度折到 [-180, 180] */
static float CarPID_Normalize180(float deg)
{
    while (deg > 180.0f)  { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

/*===================== yaw 采样 =====================*/
/**
  * 读 IMU 的 yaw，并把它展开成连续值。
  *
  * 模块输出的 yaw 会在 -180 / +180 之间跳。直接拿它做 PID，车转到边界
  * 的瞬间误差会从 0 跳到 360，控制器会当场疯掉。这里每次只取"和上一次
  * 相比差了多少"（折到 ±180 以内），再累加到一个连续值上：
  *     上一次 179.5，这一次 -179.8  ->  差 +0.3，连续值接着往上涨
  * 这样 90 度、180 度、270 度、甚至原地转好几圈都不会出问题。
  *
  * 这个函数在主循环里每圈都调（不管有没有在动），连续值才不会漏掉
  * 空闲期间车被手推动的那点角度。
  */
static void CarPID_UpdateYaw(void)
{
    float raw;
    float d;

    if (IMU_IsReady() == 0U)
    {
        s_yaw_ok     = 0U;
        s_yaw_inited = 0U;
        return;
    }

    raw = IMU_GetYaw() * CAR_PID_YAW_SIGN;

    if (s_yaw_inited == 0U)
    {
        /* 上电第一次，或者中途 IMU 掉线又接回来：连续值从当前姿态重新起算。
           如果此时正在直行，把航向目标也挪到当前姿态，免得重建的瞬间
           车头被航向环猛地拽一下。 */
        if ((s_state == CARPID_RUNNING) && (s_mode == CAR_MODE_DIST))
        {
            s_yaw_target = raw * CAR_PID_YAW_SCALE;
        }
        s_yaw_cont     = raw * CAR_PID_YAW_SCALE;
        s_yaw_last_raw = raw;
        s_yaw_inited   = 1U;
    }
    else
    {
        d = CarPID_Normalize180(raw - s_yaw_last_raw);

        /* 单次跳变过大：当成 IMU 融合毛刺丢掉，不然航向环会突然抽一下 */
        if ((d > CAR_PID_YAW_MAX_STEP_DEG) || (d < -CAR_PID_YAW_MAX_STEP_DEG))
        {
            d = 0.0f;
        }

        s_yaw_cont    += d * CAR_PID_YAW_SCALE;
        s_yaw_last_raw = raw;
    }

    /* 新模块在内部已经完成姿态融合，能读到欧拉角就说明 yaw 可用，
       没有 Fusion 的 initialising 阶段，直接标成就绪 */
    s_yaw_ok = 1U;
}

/*===================== 读四个轮子 =====================*/
/**
  * 读编码器，更新：
  *   s_speed_filt[i]  每个轮子的线速度 mm/s（一阶低通）
  *   s_traveled_mm    四个轮子的平均里程，沿动作方向，>= 0
  *
  * 【速度用真实 dt】
  *   主循环可能被 OLED 刷屏卡住几十毫秒，这里用两次采样的真实间隔算速度，
  *   不然会把 60ms 的计数差当成 10ms 的，速度直接虚高六倍。
  *   控制环里的 PID 另外用限幅后的 dt（见 CarPID_Task）。
  */
static void CarPID_ReadWheels(float dt)
{
    s32   cnt;
    s32   dcnt;
    float raw;
    float sum = 0.0f;
    u8    i;

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        cnt  = WheelX_GetCount(i);
        dcnt = cnt - s_prev_count[i];
        s_prev_count[i] = cnt;

        /* 计数差 -> 圈 -> mm -> mm/s */
        /* 转速由位置回包算，和主循环 10ms 节拍无关 */
        raw = WheelX_GetSpeedMMS(i);

        if (s_speed_init[i] == 0U)
        {
            s_speed_filt[i] = raw;
            s_speed_init[i] = 1U;
        }
        else
        {
            s_speed_filt[i] += CAR_PID_SPEED_LPF * (raw - s_speed_filt[i]);
        }

        /* 累计里程：直接用"当前 - 基准"，不靠速度积分，不会积累误差。
           横移时四个轮子两正两反，取绝对值再平均，和 Motion_StrafeDistance 一个算法 */
        dcnt = cnt - s_base_count[i];
        if (s_strafe_side != 0)
        {
            if (dcnt < 0) { dcnt = -dcnt; }
        }
        sum += ((float)dcnt / WHEEL_X_UNITS_PER_REV) * WHEEL_CIRCUM_MM;
    }

    s_traveled_mm = (sum / (float)MOTOR_COUNT) * (float)s_dir;

    /* 斜着走时四轮平均只是前进方向投影，沿斜线的路程要除以 cos45° */
    if (s_diag_side != 0)
    {
        s_traveled_mm *= 1.0f / CAR_PID_DIAG_SCALE;
    }

    /* 横移时轮子行程比实际横向距离多，按标定系数换算回实际距离 */
    if (s_strafe_side != 0)
    {
        s_traveled_mm /= CAR_PID_STRAFE_GAIN;
    }

    /* 反向走的时候算出来是负的，统一翻成正的"已经走了多少" */
    if (s_traveled_mm < 0.0f)
    {
        s_traveled_mm = 0.0f;
    }
}

/*===================== 四个轮子输出 =====================*/
/**
  * 把"前进速度 + 逆时针差速"拆成四个轮子的目标速度，再各自跑轮速 PID。
  *
  * vx_mms    前进速度，mm/s，正 = 前进
  * vy_mms    横向速度（mm/s），正 = 向右；直走时给 0
  * w_ccw_mms 差速，mm/s，正 = 逆时针（左轮后退、右轮前进）
  * dt        控制周期，秒
  *
  * Mecanum_Mix() 的 w 是"正 = 顺时针"，和这里相反，所以传进去之前取反。
  * 方向符号（哪两个轮子正转）全部交给 Mecanum_Mix()，它已经处理了
  * MECANUM_FLIP 和装轮朝向，这里不重复算。
  */
static void CarPID_Output(float vx_mms, float vy_mms, float w_ccw_mms, float dt)
{
    s16   mix[MOTOR_COUNT];
    s16   vx;
    s16   vy;
    s16   w_cw;

    /* Mecanum_Mix 按 ±MECANUM_MIX_MAX（600）混控，Motor_SetSpeed 仍按 ±500 限输出 */
    if (vx_mms > (float)CAR_PID_SPEED_MAX)   { vx_mms = (float)CAR_PID_SPEED_MAX; }
    if (vx_mms < -(float)CAR_PID_SPEED_MAX)  { vx_mms = -(float)CAR_PID_SPEED_MAX; }
    if (vy_mms > (float)CAR_PID_SPEED_MAX)   { vy_mms = (float)CAR_PID_SPEED_MAX; }
    if (vy_mms < -(float)CAR_PID_SPEED_MAX)  { vy_mms = -(float)CAR_PID_SPEED_MAX; }
    if (w_ccw_mms > (float)CAR_PID_SPEED_MAX)  { w_ccw_mms = (float)CAR_PID_SPEED_MAX; }
    if (w_ccw_mms < -(float)CAR_PID_SPEED_MAX) { w_ccw_mms = -(float)CAR_PID_SPEED_MAX; }

    vx   = (s16)vx_mms;
    vy   = (s16)vy_mms;
    w_cw = (s16)(-w_ccw_mms);       /* 逆时针为正 -> Mecanum_Mix 的顺时针为正 */

    Mecanum_Mix(vx, vy, w_cw, mix);

    /* X42S 是闭环步进，驱动器内部自己用电机编码器做速度环；
       CPU 不再跑轮速 PID，直接把四个轮子的目标 mm/s 发给驱动器。 */
    WheelX_SetSpeedAll(mix);
}

/*===================== 收工 =====================*/
static void CarPID_Finish(CarPIDState_t st)
{
    s_turn_cmd = 0.0f;
    Mecanum_Stop();
    s_state      = st;
    s_mode       = CAR_MODE_NONE;
    s_elapsed_ms = Tick_Elapsed(s_start_ms);
}

/*===================== 公共启动 =====================*/
/**
  * 三个动作函数最后都走这里：停掉另一套运动、抄编码器基准、清 PID。
  * 返回 1 = 启动成功，0 = 正在忙。
  * 【注意】这里不碰目标值，目标由调用者在启动成功后填。
  */
static u8 CarPID_StartCommon(u8 mode)
{
    s32 c;
    u8  i;

    if (s_state == CARPID_RUNNING)
    {
        return 0U;
    }

    /* 同一时间只能有一套运动控制碰电机 */
    Motion_Abort();

    /* 先把四轮最新位置读回来，再取本段基准；避免位置模式转弯后
       基准用到旧值，导致后面每段直线越走越偏。 */
    WheelX_SyncPositions();

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        c = WheelX_GetCount(i);
        s_base_count[i] = c;
        s_prev_count[i] = c;

        s_speed_filt[i] = 0.0f;
        s_speed_init[i] = 0U;

        PID_Reset(&s_wheel_pid[i]);
    }

    PID_Reset(&s_dist_pid);
    PID_Reset(&s_yaw_pid);
    PID_Reset(&s_turn_pid);

    s_mode        = mode;
    s_diag_side   = 0;
    s_strafe_side = 0;
    s_traveled_mm = 0.0f;
    s_remain_mm   = 0.0f;
    s_remain_yaw  = 0.0f;
    s_yaw_rate    = 0.0f;
    s_turn_settle = 0U;
    s_turn_wheel_ok = 0U;
    s_turn_cmd    = 0.0f;
    s_yaw_cmd     = 0.0f;
    s_turn_tol_use       = CAR_PID_TURN_TOL_DEG;
    s_turn_final_tol_use = CAR_PID_TURN_FINAL_TOL_DEG;
    s_turn_min_err_use   = CAR_PID_TURN_MIN_ERR_DEG;
#if (CAR_PID_TURN_USE_ENCODER != 0)
    s_turn_enc_phase   = 0U;
#if ((CAR_PID_TURN_USE_ENCODER != 0) && (CAR_PID_TURN_CLOSED_ENABLE != 0))
    s_turn_closed_rounds = 0U;
    s_turn_closed_rate   = 0.0f;
    PID_Reset(&s_turn_closed_pid);
#endif
#endif
    s_yaw_start   = s_yaw_cont;

    /* 软启动和横向偏移都从这一段的起点重新算 */
    s_v_ramp      = 0.0f;
    s_cross_mm    = 0.0f;

    /* 有指定航向时，本段锁这个绝对角度（不是锁启动瞬间的车头） */
    /* 预置航向只给直行/斜走/横移锁车头用。原地转弯不能用：
       用了以后转弯起点就变成预置值而不是当前车头，
       实际转出来的角度 = 指令角度 + (预置值 - 当前车头)，
       每次差多少都不一样，正好是那种“一会儿多一会儿少”。 */
    if (s_next_yaw_valid != 0U)
    {
        if (mode != CAR_MODE_TURN)
        {
            s_yaw_start = s_next_yaw;
        }
        s_next_yaw_valid = 0U;
    }

    s_yaw_target  = s_yaw_start;
    s_yaw_target_ramp = s_yaw_cont;
    s_prev_yaw    = s_yaw_cont;
    s_start_ms    = Tick_Get();
    s_last_ctrl_ms = s_start_ms;
    s_elapsed_ms  = 0U;
    s_state       = CARPID_RUNNING;

    return 1U;
}

/*===================== 定距控制 =====================*/
static void CarPID_ControlDistance(float dt)
{
    float remain;
    float v_mag;
    float w_ccw;
    float yaw_cmd;
    float cross_corr;
    float v_avg;
    float v_path;
    float vx;
    float vy;

    remain = s_target_abs_mm - s_traveled_mm;
    if (remain < 0.0f)
    {
        remain = 0.0f;
    }
    s_remain_mm = remain;

    /* 到了（或者因为惯性冲过头了）就刹车 */
    if (remain <= CAR_PID_STOP_MM)
    {
        CarPID_Finish(CARPID_DONE);
        return;
    }

    /* 距离外环：还剩得远就全速，快到了自动减速 */
    v_mag = PID_Update(&s_dist_pid, s_target_abs_mm, s_traveled_mm, dt);

    if (v_mag < 0.0f)
    {
        v_mag = 0.0f;
    }
    if (v_mag > s_cruise)
    {
        v_mag = s_cruise;
    }

    /* 软启动：目标速度按加速度上限往上爬，不一步给到巡航速度。
       四个轮子克服静摩擦、拖减速箱的时间不一样，速度越高，
       同样长的时间差里车头歪得越多；慢慢加起来，航向环来得及拉住。
       这里只限"往上涨"，减速照旧听距离环的，到点才能及时停住 */
    if (v_mag > (s_v_ramp + CAR_PID_ACCEL_MM_S2 * dt))
    {
        v_mag = s_v_ramp + CAR_PID_ACCEL_MM_S2 * dt;
    }

    /* 速度太低电机推不动，会卡在离目标几毫米的地方等超时。
       这里给一个下限，到了 STOP_MM 以内反正就刹车了，不会冲太远 */
    if (v_mag < CAR_PID_MIN_SPEED_MM_S)
    {
        v_mag = CAR_PID_MIN_SPEED_MM_S;
        if (v_mag > s_cruise)
        {
            v_mag = s_cruise;
        }
    }

    /* 大航向误差（被撞、车轮打滑）：先减速、清积分，稳住方向再恢复速度。
       不这么做的话，高速下航向环满输出来回抢，看起来就是车在剧烈抖动 */
    if (s_yaw_ok != 0U)
    {
        float yaw_err;
        float yaw_abs;
        float k;

        yaw_err = s_yaw_target - s_yaw_cont;
        if (yaw_err > 180.0f)
        {
            yaw_err -= 360.0f;
        }
        if (yaw_err < -180.0f)
        {
            yaw_err += 360.0f;
        }
        yaw_abs = (yaw_err > 0.0f) ? yaw_err : -yaw_err;

        if (yaw_abs > CAR_PID_RECOVER_DEG)
        {
            k = CAR_PID_RECOVER_DEG / yaw_abs;
            if (k < CAR_PID_RECOVER_MIN_K)
            {
                k = CAR_PID_RECOVER_MIN_K;
            }
            v_mag *= k;                 /* 误差越大走得越慢 */
            PID_Reset(&s_yaw_pid);      /* 大误差期间只用 P+D，防止积分来回甩 */
        }
    }

    s_v_ramp = v_mag;

    /* 航向环：把车头拉回起始方向。IMU 没准备好就不纠方向 */
    if (s_yaw_ok != 0U)
    {
        if (s_strafe_side == 0)
        {
            /* 横向偏移估计：车头歪 theta 度往前走，横向就会以 v*theta 的速度偏。
               把每一拍的 v*theta*dt 累起来，就是相对这条直线偏了多少毫米。
               theta 用弧度（度 x 0.0174533）。平时 theta 只有几度，sin ≈ 本身，
               不用劳驾 sinf()，省 Flash 也省时间。
               前进为正、后退为负：倒车时 s_speed_filt 是负的，偏移方向自动翻过来 */
            v_avg = 0.25f * (s_speed_filt[0] + s_speed_filt[1] +
                             s_speed_filt[2] + s_speed_filt[3]);
            v_path = v_avg;
            if (s_diag_side != 0)
            {
                v_path *= 1.0f / CAR_PID_DIAG_SCALE;   /* 斜走时四轮平均只是 vx 分量 */
            }
            s_cross_mm += v_path * (s_yaw_cont - s_yaw_target_ramp) * 0.0174533f * dt;

            /* 兜个底：被挡住 / 编码器抽风时别让这个数无限涨 */
            if (s_cross_mm > 400.0f)  { s_cross_mm = 400.0f; }
            if (s_cross_mm < -400.0f) { s_cross_mm = -400.0f; }

            /* 往左偏了（cross > 0）就把目标航向往右带一点，偏得越多带得越多，
               但最多带 CROSS_MAX_DEG 度。这一项让车不是"歪着走直线"，
               而是真的往那条线靠回来。
               【乘 s_dir 的原因】倒车时车头往左转，车尾是往右去的；
               要让车尾往左回来，车头反而得往右转。所以倒车段纠偏方向要翻过来 */
            cross_corr = CAR_PID_CROSS_KP * s_cross_mm * (float)s_dir;
            if (cross_corr > CAR_PID_CROSS_MAX_DEG)  { cross_corr = CAR_PID_CROSS_MAX_DEG; }
            if (cross_corr < -CAR_PID_CROSS_MAX_DEG) { cross_corr = -CAR_PID_CROSS_MAX_DEG; }
        }
        else
        {
            /* 横移时 vx = 0，上面的横向偏移估计不适用，只靠航向环保持车头 */
            cross_corr = 0.0f;
        }
        if (CAR_PID_YAW_TARGET_RATE_DEG_S > 0.0f)
        {
            float tstep = CAR_PID_YAW_TARGET_RATE_DEG_S * dt;

            if (s_yaw_target_ramp < (s_yaw_target - tstep))
            {
                s_yaw_target_ramp += tstep;
            }
            else if (s_yaw_target_ramp > (s_yaw_target + tstep))
            {
                s_yaw_target_ramp -= tstep;
            }
            else
            {
                s_yaw_target_ramp = s_yaw_target;
            }
        }
        else
        {
            s_yaw_target_ramp = s_yaw_target;
        }

        yaw_cmd = s_yaw_target_ramp - cross_corr + CAR_PID_YAW_TRIM_DEG;

        w_ccw = PID_Update(&s_yaw_pid, yaw_cmd, s_yaw_cont, dt);

        if (w_ccw > CAR_PID_YAW_W_MAX)  { w_ccw = CAR_PID_YAW_W_MAX; }
        if (w_ccw < -CAR_PID_YAW_W_MAX) { w_ccw = -CAR_PID_YAW_W_MAX; }
    }
    else
    {
        PID_Reset(&s_yaw_pid);
        w_ccw = 0.0f;
    }

    /* 斜走时外环输出的是斜线的速度，vx / vy 都取 cos45°；
       直行时 s_diag_side = 0，只有 vx；
       横移时 vx = 0，只有 vy；
       vy 的方向由 CAR_PID_DIAG_VY_SIGN 决定（实车验证取 +1 才是右前方）。 */
    /* 航向差速加斜坡：IMU 小抖动不会让车瞬间抽一下 */
    if (CAR_PID_YAW_ACCEL_MM_S2 > 0.0f)
    {
        float ystep = CAR_PID_YAW_ACCEL_MM_S2 * dt;

        if (w_ccw > (s_yaw_cmd + ystep)) { w_ccw = s_yaw_cmd + ystep; }
        if (w_ccw < (s_yaw_cmd - ystep)) { w_ccw = s_yaw_cmd - ystep; }
    }
    s_yaw_cmd = w_ccw;

    if (s_strafe_side != 0)
    {
        vx = 0.0f;
        vy = -v_mag * CAR_PID_STRAFE_GAIN * (float)s_strafe_side;
    }
    else if (s_diag_side != 0)
    {
        vx = v_mag * (float)s_dir * CAR_PID_DIAG_SCALE;
        vy = vx * (float)s_diag_side * CAR_PID_DIAG_VY_SIGN;
    }
    else
    {
        vx = v_mag * (float)s_dir;
        vy = 0.0f;
    }

    CarPID_Output(vx, vy, w_ccw, dt);
}

/*===================== 转弯融合：轮编码器 + 陀螺仪 =====================*/
/* 四个轮子 (右 - 左) / 2，逆时针为正，单位 mm。
   原地转时左右轮一正一反，正好等于单侧轮子滚过的弧长。 */
static float CarPID_WheelTurnMM(void)
{
    float l;
    float r;

    l = 0.5f * (WheelX_GetDistanceMM(0) + WheelX_GetDistanceMM(1));
    r = 0.5f * (WheelX_GetDistanceMM(2) + WheelX_GetDistanceMM(3));

    return 0.5f * (r - l);
}

/* 转弯开始时记基准：轮子里程和当时的 yaw */
static void CarPID_TurnWheelStart(void)
{
    s_turn_wheel_base_mm = CarPID_WheelTurnMM();
    s_turn_wheel_yaw0    = s_yaw_start;
    s_turn_wheel_deg     = 0.0f;
    s_turn_wheel_ok      = 1U;
}

/* 轮式转角 = 轮子弧长 / 有效半径。
   有效半径先按 (前后轮距 + 左右轮距)/2 估，实车用 GAIN 标定。 */
static float CarPID_WheelYawNow(void)
{
    float arc;

    arc = CarPID_WheelTurnMM() - s_turn_wheel_base_mm;

    s_turn_wheel_deg = arc * (57.29578f / CAR_PID_TURN_WHEEL_EFF_MM);

    return s_turn_wheel_yaw0 + s_turn_wheel_deg;
}

/* 转弯控制用的 yaw：陀螺仪 + 轮式转角按 W 加权。
   W = 0 时返回纯陀螺仪（和原来完全一样），但轮式转角仍会更新，方便标定。 */
static float CarPID_TurnYawNow(void)
{
    float wy;
    float g;
    float w;

    if (s_turn_wheel_ok == 0U)
    {
        return s_yaw_cont;
    }

    wy = CarPID_WheelYawNow();

    /* 安全保护：轮式和陀螺仪都已经转过 5 度以上、方向却相反，
       说明轮子方向或位置符号设反了，本次转弯直接退回纯陀螺仪，
       否则融合会越转越偏。 */
    g = s_yaw_cont - s_turn_wheel_yaw0;
    w = s_turn_wheel_deg;
    /* 方向相反，或轮式读数大得离谱/小得离谱（轮子没回包、标定错），
       本次转弯退回纯陀螺仪，别被错误反馈带偏。 */
    if ((CarPID_AbsF(g) > 5.0f) && ((w * g) < 0.0f))
    {
        return s_yaw_cont;
    }
    if ((CarPID_AbsF(g) > 10.0f) &&
        ((CarPID_AbsF(w) < (0.4f * CarPID_AbsF(g))) ||
         (CarPID_AbsF(w) > (2.5f * CarPID_AbsF(g)))))
    {
        return s_yaw_cont;
    }

    return s_yaw_cont + CAR_PID_TURN_FUSE_W * (wy - s_yaw_cont);
}


/*===================== 转弯：步进位置模式（编码器） =====================*/
#if (CAR_PID_TURN_USE_ENCODER != 0)
/* 把一次转角换成四个轮子的相对弧长，交给 X42S 位置模式。
   位置模式内部闭环走到指定脉冲，每次转弯每个轮子走的路程都一样；
   陀螺仪只负责最后的绝对角度复核。 */
static void CarPID_TurnEncoderMove(float deg, float speed)
{
    float arc;
    float mm[4];
    u8    i;

    if ((deg > -0.01f) && (deg < 0.01f))
    {
        return;
    }

    /* 固定比例：|deg| < 135 用 s_turn_enc_scale（上电 1.006），
       >=135 用 s_turn_enc_scale_big（上电 0.972）；无陀螺仪反馈。 */
    arc = ((deg > 0.0f) ? deg : -deg) * 0.01745329252f
        * CAR_PID_TURN_WHEEL_EFF_MM;
#if (CAR_PID_TURN_ENC_GYRO_LEARN != 0)
    if ((deg > 135.0f) || (deg < -135.0f))
    {
        arc *= s_turn_enc_scale_big;
    }
    else
    {
        arc *= s_turn_enc_scale;
    }
#endif

    /* 逆时针（deg > 0）：右轮 2/3 向前，左轮 0/1 向后 */
    for (i = 0U; i < 4U; i++)
    {
        if (i < 2U)
        {
            mm[i] = (deg > 0.0f) ? -arc : arc;
        }
        else
        {
            mm[i] = (deg > 0.0f) ? arc : -arc;
        }
    }

    WheelX_MoveRelativeMM(mm, speed, (u8)CAR_PID_TURN_ENC_ACC);
}

/* 位置模式转角：编码器前馈转到位 -> 停稳 -> IMU 角度闭环修正 -> 完成。
   编码器负责快速转大部分角度；IMU 只修最后几度，保证每次车体角度一致。
   目标角 s_turn_target_abs = 转弯开始 yaw + 指令角，是相对角，
   所以每次上电/重启都不会受初始朝向影响。 */
static void CarPID_ControlTurnEncoder(float dt, float dt_rate)
{
#if (CAR_PID_TURN_CLOSED_ENABLE != 0)
    float err;
    float yaw_now;
    float rate;
    float w;
#endif

    (void)dt;
    (void)dt_rate;

    if (s_yaw_ok == 0U)
    {
        CarPID_Finish(CARPID_ERROR);
        return;
    }

    if (dt_rate < 0.001f)
    {
        dt_rate = 0.001f;
    }

    if (s_turn_enc_phase == 1U)
    {
        if (WheelX_PosMoveBusy() != 0U)
        {
            return;
        }

        s_turn_enc_phase   = 2U;
        s_turn_enc_wait_ms = Tick_Get();
        return;
    }

    if (s_turn_enc_phase == 2U)
    {
        if (Tick_Elapsed(s_turn_enc_wait_ms) < CAR_PID_TURN_ENC_SETTLE_MS)
        {
            return;
        }

#if (CAR_PID_TURN_CLOSED_ENABLE != 0)
        /* 大角度才做闭环修正；视觉对位的小角度由摄像头下一轮迭代 */
        if ((CarPID_AbsF(s_turn_enc_cmd_deg) >= CAR_PID_TURN_CLOSED_MIN_DEG) &&
            (s_turn_closed_rounds < CAR_PID_TURN_CLOSED_MAX_ROUNDS))
        {
            /* 不折返到 ±180：yaw 是连续量，180 度转弯要保持原转向；
               折返会在 180 度边界选错方向。 */
            err = s_turn_target_abs - s_yaw_cont;

            if ((CarPID_AbsF(err) > CAR_PID_TURN_CLOSED_TOL_DEG) &&
                (CarPID_AbsF(err) <= CAR_PID_TURN_CLOSED_MAX_ERR_DEG))
            {
                s_turn_closed_rounds++;
                s_turn_closed_start_ms = Tick_Get();
                s_turn_closed_last_yaw = s_yaw_cont;
                s_turn_closed_rate     = 0.0f;

                PID_Reset(&s_turn_closed_pid);

                s_turn_cmd       = 0.0f;
                s_turn_enc_phase = 3U;
                return;
            }
        }
#endif

        /* 不需要闭环或已经在容差内：记录显示误差并完成 */
        s_turn_err_final = s_turn_enc_cmd_deg - (s_yaw_cont - s_turn_enc_yaw0);
        CarPID_Finish(CARPID_DONE);
        return;
    }

#if (CAR_PID_TURN_CLOSED_ENABLE != 0)
    if (s_turn_enc_phase == 3U)
    {
        /* 超时保护：修正太久就结束，误差留给下一段直行航向环 */
        if (Tick_Elapsed(s_turn_closed_start_ms) >= CAR_PID_TURN_CLOSED_MAX_MS)
        {
            s_turn_cmd = 0.0f;
            WheelX_StopAll();
            s_turn_closed_wait_ms = Tick_Get();
            s_turn_enc_phase = 4U;
            return;
        }

        yaw_now = s_yaw_cont;
        err = s_turn_target_abs - yaw_now;

        /* IMU jump / gross error: abandon the trim, keep the encoder result. */
        if (CarPID_AbsF(err) > CAR_PID_TURN_CLOSED_MAX_ERR_DEG)
        {
            s_turn_cmd = 0.0f;
            WheelX_StopAll();
            s_turn_closed_wait_ms = Tick_Get();
            s_turn_enc_phase = 4U;
            return;
        }

        rate = (yaw_now - s_turn_closed_last_yaw) / dt_rate;
        s_turn_closed_last_yaw = yaw_now;
        s_turn_closed_rate += CAR_PID_SPEED_LPF * (rate - s_turn_closed_rate);

        /* 到位且基本停稳：刹车，进入停稳确认 */
        if ((CarPID_AbsF(err) <= CAR_PID_TURN_CLOSED_TOL_DEG) &&
            (CarPID_AbsF(s_turn_closed_rate) <= CAR_PID_TURN_CLOSED_RATE_TOL_DPS))
        {
            s_turn_cmd = 0.0f;
            WheelX_StopAll();
            s_turn_closed_wait_ms = Tick_Get();
            s_turn_enc_phase = 4U;
            return;
        }

        w = PID_Update(&s_turn_closed_pid, s_turn_target_abs, yaw_now, dt);

        /* 离目标还远但 PID 输出太小时，给最小速度克服静摩擦 */
        if ((CarPID_AbsF(err) > CAR_PID_TURN_CLOSED_TOL_DEG) &&
            (CarPID_AbsF(w) < CAR_PID_TURN_CLOSED_W_MIN))
        {
            w = (err > 0.0f) ? CAR_PID_TURN_CLOSED_W_MIN
                             : -CAR_PID_TURN_CLOSED_W_MIN;
        }

        if (w > CAR_PID_TURN_CLOSED_W_MAX)  { w = CAR_PID_TURN_CLOSED_W_MAX; }
        if (w < -CAR_PID_TURN_CLOSED_W_MAX) { w = -CAR_PID_TURN_CLOSED_W_MAX; }

        s_turn_cmd = w;
        CarPID_Output(0.0f, 0.0f, w, dt);
        return;
    }

    if (s_turn_enc_phase == 4U)
    {
        if (Tick_Elapsed(s_turn_closed_wait_ms) < CAR_PID_TURN_CLOSED_SETTLE_MS)
        {
            return;
        }

        err = s_turn_target_abs - s_yaw_cont;

        /* 停稳后还在容差外：允许有限次再修一次 */
        if ((CarPID_AbsF(err) > CAR_PID_TURN_CLOSED_TOL_DEG) &&
            (CarPID_AbsF(err) <= CAR_PID_TURN_CLOSED_MAX_ERR_DEG) &&
            (s_turn_closed_rounds < CAR_PID_TURN_CLOSED_MAX_ROUNDS))
        {
            s_turn_enc_phase = 2U;
            s_turn_enc_wait_ms = Tick_Get();
            return;
        }

        s_turn_err_final = s_turn_enc_cmd_deg - (s_yaw_cont - s_turn_enc_yaw0);
        CarPID_Finish(CARPID_DONE);
        return;
    }
#endif

    return;
}

#endif


/*===================== 定角控制 =====================*/
/**
  * dt      给 PID 用的控制周期（限幅后）
  * dt_rate 给角速度计算用的真实周期
  */
static void CarPID_ControlTurn(float dt, float dt_rate)
{
    float err;
    float abs_err;
    float w_ccw;
    float raw_rate;
    float w_limit;
    float yaw_now;

#if (CAR_PID_TURN_USE_ENCODER != 0)
    /* 编码器位置模式：路线转弯、视觉小角度修正都走这里，提前 return；
       下面的陀螺仪 s_turn_pid 逻辑不会执行。 */
    if (s_turn_enc_phase != 0U)
    {
        CarPID_ControlTurnEncoder(dt, dt_rate);
        return;
    }
#endif

    /* 转到一半 IMU 没了：原地转没有别的反馈，只能刹车报错 */
    if (s_yaw_ok == 0U)
    {
        CarPID_Finish(CARPID_ERROR);
        return;
    }

    /* 融合 yaw（W = 0 时就是纯陀螺仪，行为不变） */
    yaw_now = CarPID_TurnYawNow();

    /* 连续 yaw 做差，不折返，所以转 270 度就是 270 度，不会走成 -90 */
    err = s_turn_target_abs - yaw_now;
    s_remain_yaw = err;

    /* OLED 显示用：相对"指令角度"的真实残差（把补偿加回去）。
       负 = 多转了，正 = 还差一点 */
    s_turn_err_final = err - s_turn_trim_deg;

    /* 离目标还远时清掉积分：这段主要靠 P 项推着转，
       积分攒下来只会在到位后继续往前推，造成冲过头。 */
    if (CarPID_AbsF(err) > CAR_PID_TURN_SLOW_DEG)
    {
        s_turn_pid.integral = 0.0f;
    }

    raw_rate = (yaw_now - s_prev_yaw) / dt_rate;
    s_prev_yaw = yaw_now;
    s_yaw_rate += CAR_PID_SPEED_LPF * (raw_rate - s_yaw_rate);

    /* ---- 到位判定：先主动刹住，等惯性走完再看最终误差 ----
       原来一满足容差就直接 Mecanum_Stop()，轮子的惰性还会带着多转一点。
       现在直接把四轮短路制动 CAR_PID_TURN_SETTLE_MS，
       停稳后误差超过 FINAL_TOL 就放开 PID 往回修。 */
    if (s_turn_settle == 1U)
    {
        if (Tick_Elapsed(s_turn_settle_ms) < CAR_PID_TURN_SETTLE_MS)
        {
            s_turn_cmd = 0.0f;
            WheelX_StopAll();                       /* 步进零速，闭环锁住 */
            return;
        }

        if (CarPID_AbsF(err) <= s_turn_final_tol_use)
        {
            CarPID_Finish(CARPID_DONE);
            return;
        }

        /* 惯性冲过头了：积分清零，马上往回修 */
        s_turn_pid.integral = 0.0f;
        s_turn_settle = 2U;
    }

    if ((s_turn_settle == 0U) &&
        (CarPID_AbsF(err) <= s_turn_tol_use) &&
        (CarPID_AbsF(s_yaw_rate) <= CAR_PID_TURN_RATE_TOL))
    {
        s_turn_settle    = 1U;
        s_turn_settle_ms = Tick_Get();
        s_turn_cmd       = 0.0f;
        WheelX_StopAll();
        return;
    }

    if ((s_turn_settle == 2U) &&
        (CarPID_AbsF(err) <= s_turn_final_tol_use) &&
        (CarPID_AbsF(s_yaw_rate) <= CAR_PID_TURN_RATE_TOL))
    {
        CarPID_Finish(CARPID_DONE);
        return;
    }

    /* 快到目标角度时提前按比例收速：
       DECEL_DEG 以外全速，DECEL_DEG~SLOW_DEG 线性降到 SLOW_W，
       SLOW_DEG 以内用 SLOW_W，最后 FINE_DEG 再用 FINE_W 慢慢靠，
       避免高速转过头再往回修。 */
    abs_err = CarPID_AbsF(err);

    if (abs_err <= CAR_PID_TURN_FINE_DEG)
    {
        w_limit = CAR_PID_TURN_FINE_W;
    }
    else if (abs_err <= CAR_PID_TURN_SLOW_DEG)
    {
        w_limit = CAR_PID_TURN_SLOW_W;
    }
    else if ((abs_err < CAR_PID_TURN_DECEL_DEG) &&
             (s_cruise > CAR_PID_TURN_SLOW_W))
    {
        w_limit = CAR_PID_TURN_SLOW_W +
                  (s_cruise - CAR_PID_TURN_SLOW_W) *
                  (abs_err - CAR_PID_TURN_SLOW_DEG) /
                  (CAR_PID_TURN_DECEL_DEG - CAR_PID_TURN_SLOW_DEG);
    }
    else
    {
        w_limit = s_cruise;
    }

    if (w_limit > s_cruise) { w_limit = s_cruise; }

    /* PID 内部按 ±w_limit 限幅，积分饱和判断也跟着这个范围走 */
    PID_SetOutputLimit(&s_turn_pid, -w_limit, w_limit);
    w_ccw = PID_Update(&s_turn_pid, s_turn_target_abs, yaw_now, dt);

    /* 离目标还远但 PID 输出太小，轮子可能被静摩擦卡住。
       补一个最小差速，等误差进入 TURN_MIN_ERR_DEG 以内就不再补了 */
    if ((CarPID_AbsF(err) > s_turn_min_err_use) &&
        (CarPID_AbsF(w_ccw) < CAR_PID_TURN_MIN_W))
    {
        w_ccw = (err > 0.0f) ? CAR_PID_TURN_MIN_W : -CAR_PID_TURN_MIN_W;

        if (w_ccw > w_limit)  { w_ccw = w_limit; }
        if (w_ccw < -w_limit) { w_ccw = -w_limit; }
    }

    /* 差速指令做加速斜坡：起步时电流不会一下冲到最大，
       避免转弯中途瞬间拉低电源导致二维码模块重启/车身抽一下。
       只限制同方向加速；刹车和反向修正立即执行，不影响到位。 */
    if ((CAR_PID_TURN_ACCEL_MM_S2 > 0.0f) &&
        ((w_ccw * s_turn_cmd) >= 0.0f) &&
        (CarPID_AbsF(w_ccw) > CarPID_AbsF(s_turn_cmd)))
    {
        float step = CAR_PID_TURN_ACCEL_MM_S2 * dt;

        if (w_ccw > (s_turn_cmd + step)) { w_ccw = s_turn_cmd + step; }
        if (w_ccw < (s_turn_cmd - step)) { w_ccw = s_turn_cmd - step; }
    }
    s_turn_cmd = w_ccw;

    CarPID_Output(0.0f, 0.0f, w_ccw, dt);
}

/*===================== 初始化 =====================*/
void CarPID_Init(void)
{
    u8 i;

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        /* 兼容旧代码：只初始化，不参与控制；X42S 驱动器内部已有速度环。
           调 CAR_PID_WHEEL_* 不会改变轮速响应。 */
        PID_Init(&s_wheel_pid[i],
                 CAR_PID_WHEEL_KP, CAR_PID_WHEEL_KI, CAR_PID_WHEEL_KD,
                 -(float)MOTOR_SPEED_MAX, (float)MOTOR_SPEED_MAX);
        PID_SetIntegralLimit(&s_wheel_pid[i], CAR_PID_WHEEL_I_LIMIT);

        s_base_count[i] = 0;
        s_prev_count[i] = 0;
        s_speed_filt[i] = 0.0f;
        s_speed_init[i] = 0U;
    }

    /* 距离环的输出上限在每次启动时按调用者给的速度重设，这里先给个初值 */
    PID_Init(&s_dist_pid,
             CAR_PID_DIST_KP, CAR_PID_DIST_KI, CAR_PID_DIST_KD,
             0.0f, 1.0f);
    PID_SetIntegralLimit(&s_dist_pid, CAR_PID_DIST_I_LIMIT);

    PID_Init(&s_yaw_pid,
             CAR_PID_YAW_KP, CAR_PID_YAW_KI, CAR_PID_YAW_KD,
             -CAR_PID_YAW_W_MAX, CAR_PID_YAW_W_MAX);
    PID_SetIntegralLimit(&s_yaw_pid, CAR_PID_YAW_I_LIMIT);
    PID_SetDeadband(&s_yaw_pid, CAR_PID_YAW_DEADBAND);

    /* 角度环的输出上限每次启动时按 speed 参数重设 */
    /* s_turn_pid 仅 CAR_PID_TURN_USE_ENCODER=0 的陀螺仪转弯使用；
       当前编码器位置模式在 CarPID_ControlTurn() 里提前 return，不会执行到这里。 */
    PID_Init(&s_turn_pid,
             CAR_PID_TURN_KP, CAR_PID_TURN_KI, CAR_PID_TURN_KD,
             -(float)MOTOR_SPEED_MAX, (float)MOTOR_SPEED_MAX);
    PID_SetIntegralLimit(&s_turn_pid, CAR_PID_TURN_I_LIMIT);

#if ((CAR_PID_TURN_USE_ENCODER != 0) && (CAR_PID_TURN_CLOSED_ENABLE != 0))
    PID_Init(&s_turn_closed_pid,
             CAR_PID_TURN_CLOSED_KP, CAR_PID_TURN_CLOSED_KI, CAR_PID_TURN_CLOSED_KD,
             -CAR_PID_TURN_CLOSED_W_MAX, CAR_PID_TURN_CLOSED_W_MAX);
    PID_SetIntegralLimit(&s_turn_closed_pid, CAR_PID_TURN_CLOSED_I_LIMIT);
    PID_SetDeadband(&s_turn_closed_pid, CAR_PID_TURN_CLOSED_TOL_DEG);
#endif

    s_state        = CARPID_IDLE;
    s_mode         = CAR_MODE_NONE;
    s_target_mm    = 0;
    s_target_abs_mm = 0.0f;
    s_traveled_mm  = 0.0f;
    s_remain_mm    = 0.0f;
    s_turn_target_abs    = 0.0f;
    s_target_yaw_display = 0.0f;
    s_remain_yaw   = 0.0f;
    s_yaw_rate     = 0.0f;
    s_yaw_cont     = 0.0f;
    s_yaw_last_raw = 0.0f;
    s_yaw_start    = 0.0f;
    s_yaw_target   = 0.0f;
    s_prev_yaw     = 0.0f;
    s_yaw_inited   = 0U;
    s_yaw_ok       = 0U;
    s_next_yaw_valid = 0U;
    s_turn_trim_deg  = 0.0f;
    s_turn_err_final = 0.0f;
#if (CAR_PID_TURN_USE_ENCODER != 0)
    s_turn_enc_phase   = 0U;
    s_turn_enc_wait_ms = 0U;
#if (CAR_PID_TURN_ENC_GYRO_LEARN != 0)
    s_turn_enc_scale       = CAR_PID_TURN_ENC_SCALE_INIT;
    s_turn_enc_scale_big   = CAR_PID_TURN_ENC_SCALE_BIG_INIT;
#endif
#endif
    s_next_yaw       = 0.0f;
    s_cruise       = 0.0f;
    s_dir          = 1;
    s_diag_side    = 0;
    s_strafe_side  = 0;
    s_v_ramp       = 0.0f;
    s_cross_mm     = 0.0f;
    s_start_ms     = Tick_Get();
    s_last_ctrl_ms = s_start_ms;
    s_elapsed_ms   = 0U;

    /* 上电先把 IMU 现在的 yaw 接上，后面主循环每圈都会继续跟 */
    CarPID_UpdateYaw();
}

/*===================== 主循环 =====================*/
void CarPID_Task(void)
{
    u32   elapsed_ctrl;
    float dt;
    float dt_rate;

    /* 不管有没有在动都要读 yaw，连续值才不会漏掉空闲时的转动 */
    CarPID_UpdateYaw();

    if (s_state != CARPID_RUNNING)
    {
        WheelX_SetFastUpdate(0U);
        return;
    }

    elapsed_ctrl = Tick_Elapsed(s_last_ctrl_ms);
    if (elapsed_ctrl < CAR_PID_PERIOD_MS)
    {
        return;
    }

    s_last_ctrl_ms = Tick_Get();

    /* 真实间隔：算轮速和角速度用 */
    dt_rate = (float)elapsed_ctrl / 1000.0f;
    if (dt_rate <= 0.0f)
    {
        return;
    }

    /* PID 用的间隔：主循环被卡住（刷屏）时不让微分项炸掉 */
    dt = dt_rate;
    if (dt > CAR_PID_DT_MAX)
    {
        dt = CAR_PID_DT_MAX;
    }

    s_elapsed_ms = Tick_Elapsed(s_start_ms);

    /* 超时保护：编码器线断了、轮子卡住了，不能一直冲 */
    if (s_mode == CAR_MODE_TURN)
    {
        if (s_elapsed_ms >= CAR_PID_TURN_TIMEOUT_MS)
        {
            CarPID_Finish(CARPID_TIMEOUT);
            return;
        }
    }
    else
    {
        if (s_elapsed_ms >= CAR_PID_TIMEOUT_MS)
        {
            CarPID_Finish(CARPID_TIMEOUT);
            return;
        }
    }

    /* 转弯用 10ms 快速速度更新 + 纯陀螺仪；直行恢复 20ms + 位置轮询 */
#if (CAR_PID_TURN_USE_ENCODER != 0)
    /* 位置模式转弯靠 0x36 位置回报判断到位，不能停掉位置查询 */
    WheelX_SetFastUpdate(0U);
#else
    WheelX_SetFastUpdate((s_mode == CAR_MODE_TURN) ? 1U : 0U);
#endif

    CarPID_ReadWheels(dt_rate);

    if (s_mode == CAR_MODE_DIST)
    {
        CarPID_ControlDistance(dt);
    }
    else if (s_mode == CAR_MODE_TURN)
    {
        CarPID_ControlTurn(dt, dt_rate);
    }
    else
    {
        CarPID_Finish(CARPID_ABORTED);
    }
}

/*===================== 启动动作 =====================*/
/* 指定下一次运动启动时要锁定的目标航向（绝对 yaw，和 CarPID_GetYaw() 同坐标）。
   给“斜走 -> 直行”这种连续动作使用：每段如果都重新锁启动瞬间的车头，
   斜走结束留下的几度误差就会被当成新的正前方，直行就会越走越偏。
   锁住最开始的车头角度后，直行段会自己把这点误差纠回来。 */
void CarPID_SetNextYawTarget(float yaw_deg)
{
    s_next_yaw       = yaw_deg;
    s_next_yaw_valid = 1U;
}

u8 CarPID_DriveDistance(s32 mm, s16 speed)
{
    if (mm == 0)
    {
        return 0U;
    }
    if (speed <= 0)
    {
        return 0U;
    }
    if (speed > (s16)CAR_PID_SPEED_MAX)
    {
        speed = (s16)CAR_PID_SPEED_MAX;
    }

    /* 先更新一次 yaw，起始车头才是最新的 */
    CarPID_UpdateYaw();

    if (CarPID_StartCommon(CAR_MODE_DIST) == 0U)
    {
        return 0U;
    }

    s_target_mm     = mm;
    s_target_abs_mm = (mm > 0) ? (float)mm : -(float)mm;
    s_dir           = (mm > 0) ? 1 : -1;
    s_cruise        = (float)speed;
    s_remain_mm     = s_target_abs_mm;

    /* 直行保持的车头 = 启动瞬间的车头（StartCommon 里已经抄进 s_yaw_start） */
    s_yaw_target = s_yaw_start;

    s_target_yaw_display = 0.0f;
    s_remain_yaw = 0.0f;

    /* 距离环输出 mm/s，上限就是调用者给的速度 */
    PID_SetOutputLimit(&s_dist_pid, 0.0f, s_cruise);

    return 1U;
}

u8 CarPID_DriveDiagonal(s32 mm, s16 speed, u8 right)
{
    if (mm <= 0)
    {
        return 0U;
    }
    if (speed <= 0)
    {
        return 0U;
    }
    if (speed > (s16)CAR_PID_SPEED_MAX)
    {
        speed = (s16)CAR_PID_SPEED_MAX;
    }

    /* 先刷新一次 yaw，斜走时车头也锁在起步方向 */
    CarPID_UpdateYaw();

    if (CarPID_StartCommon(CAR_MODE_DIST) == 0U)
    {
        return 0U;
    }

    /* 从下一拍开始，CarPID_ReadWheels() 按斜线路程累计 */
    s_diag_side = (right != 0U) ? 1 : -1;

    s_target_mm     = mm;
    s_target_abs_mm = (float)mm;
    s_dir           = 1;
    s_cruise        = (float)speed;
    s_remain_mm     = s_target_abs_mm;

    /* 车头方向不变，航向目标 = 起步车头 */
    s_yaw_target = s_yaw_start;

    s_target_yaw_display = 0.0f;
    s_remain_yaw = 0.0f;

    /* 距离环输出的 mm/s 是沿斜线的，ControlDistance 里再拆成 vx / vy */
    PID_SetOutputLimit(&s_dist_pid, 0.0f, s_cruise);

    return 1U;
}

u8 CarPID_StrafeDistance(s32 mm, s16 speed)
{
    if (mm == 0)
    {
        return 0U;
    }
    if (speed <= 0)
    {
        return 0U;
    }
    if (speed > (s16)CAR_PID_SPEED_MAX)
    {
        speed = (s16)CAR_PID_SPEED_MAX;
    }

    /* 横移时车头也要保持，先刷一次 yaw */
    CarPID_UpdateYaw();

    if (CarPID_StartCommon(CAR_MODE_DIST) == 0U)
    {
        return 0U;
    }

    /* 正 = 向右，负 = 向左。ReadWheels() 从下一拍开始按绝对轮程累计 */
    s_strafe_side = (mm > 0) ? 1 : -1;

    s_target_mm     = mm;
    s_target_abs_mm = (mm > 0) ? (float)mm : -(float)mm;
    s_dir           = 1;
    s_cruise        = (float)speed;
    s_remain_mm     = s_target_abs_mm;

    /* 车头方向不变，航向目标 = 起步车头 */
    s_yaw_target = s_yaw_start;

    s_target_yaw_display = 0.0f;
    s_remain_yaw = 0.0f;

    /* 距离环输出的是横移速度，ControlDistance 里全部给 vy */
    PID_SetOutputLimit(&s_dist_pid, 0.0f, s_cruise);

    return 1U;
}

u8 CarPID_TurnAngleExtra(float yaw_deg, s16 speed, float extra_more_deg)
{
#if (CAR_PID_TURN_USE_ENCODER == 0)
    float mag;
#endif
    if (yaw_deg == 0.0f)
    {
        return 0U;
    }
    if (speed <= 0)
    {
        return 0U;
    }
    if (speed > (s16)CAR_PID_SPEED_MAX)
    {
        speed = (s16)CAR_PID_SPEED_MAX;
    }

    CarPID_UpdateYaw();

    /* 原地转没有编码器以外的反馈，IMU 没准备好就干不了 */
    if (s_yaw_ok == 0U)
    {
        return 0U;
    }

    if (CarPID_StartCommon(CAR_MODE_TURN) == 0U)
    {
        return 0U;
    }

    /* 记下轮子里程和起始 yaw，转弯过程用轮编码器 + 陀螺仪融合 */
    CarPID_TurnWheelStart();

    /* 相对角度换成一个绝对目标。s_yaw_cont 是连续值，
       所以 +270 就是真的 270，不会因为折到 ±180 变成 -90 */
#if (CAR_PID_TURN_USE_ENCODER == 0)
    /* 转弯补偿：真车每次都多转一点时，把目标往里收一点 */
    /* 转弯补偿：小角度按 TRIM 多转一点；180 度那种大角度按 TRIM_BIG 少转一点 */
    s_turn_trim_deg = 0.0f;
    mag = (yaw_deg > 0.0f) ? yaw_deg : -yaw_deg;
    if (mag > 135.0f)
    {
        s_turn_trim_deg = (yaw_deg > 0.0f) ? ( CAR_PID_TURN_TRIM_BIG_DEG)
                                           : (-CAR_PID_TURN_TRIM_BIG_DEG);
    }
    else if (mag > 10.0f)
    {
        s_turn_trim_deg = (yaw_deg > 0.0f) ? ( CAR_PID_TURN_TRIM_DEG)
                                           : (-CAR_PID_TURN_TRIM_DEG);
    }
    /* 本次转向额外补偿：正值 = 在转向方向上多转，负值 = 少转 */
    if (extra_more_deg != 0.0f)
    {
        s_turn_trim_deg += (yaw_deg > 0.0f) ? extra_more_deg : (-extra_more_deg);
    }

#else
    /* 位置模式转弯：编码器前馈按指令角走；IMU 闭环目标加一点偏置，
       补偿停稳后回弹/IMU 提前判到位导致的偏少。 */
    s_turn_trim_deg = 0.0f;
#if (CAR_PID_TURN_CLOSED_ENABLE != 0)
    if (CarPID_AbsF(yaw_deg) >= CAR_PID_TURN_CLOSED_MIN_DEG)
    {
        if (CarPID_AbsF(yaw_deg) > 135.0f)
        {
            s_turn_trim_deg = (yaw_deg > 0.0f) ? CAR_PID_TURN_CLOSED_BIAS_BIG_DEG
                                               : -CAR_PID_TURN_CLOSED_BIAS_BIG_DEG;
        }
        else
        {
            s_turn_trim_deg = (yaw_deg > 0.0f) ? CAR_PID_TURN_CLOSED_BIAS_DEG
                                               : -CAR_PID_TURN_CLOSED_BIAS_DEG;
        }
    }

    /* 顺时针（yaw_deg < 0）统一少转 2 度；逆时针不动。 */
    if (yaw_deg < 0.0f)
    {
        s_turn_trim_deg += CAR_PID_TURN_CW_EXTRA_DEG;
    }

    /* Nav 传进来的单次额外修正：正值多转，负值少转。 */
    if (extra_more_deg != 0.0f)
    {
        s_turn_trim_deg += (yaw_deg > 0.0f) ? extra_more_deg : (-extra_more_deg);
    }
#else
    (void)extra_more_deg;
#endif
#endif

    s_turn_target_abs    = s_yaw_start + yaw_deg + s_turn_trim_deg;
    s_target_yaw_display = yaw_deg;
    s_remain_yaw         = yaw_deg;
    s_yaw_target         = s_turn_target_abs;
    s_cruise             = (float)speed;

    s_target_mm     = 0;
    s_target_abs_mm = 0.0f;
    s_remain_mm     = 0.0f;

    /* 角度环输出差速 mm/s，上限就是调用者给的速度 */
    PID_SetOutputLimit(&s_turn_pid, -s_cruise, s_cruise);

#if (CAR_PID_TURN_USE_ENCODER != 0)
    /* 闭环修正和 OLED 误差显示都要用这两个量，不能只在学习开关打开时才赋值 */
    s_turn_enc_yaw0    = s_yaw_start;
    s_turn_enc_cmd_deg = yaw_deg;
    s_turn_enc_phase = 1U;
    CarPID_TurnEncoderMove(yaw_deg, (float)speed);
#endif

    return 1U;
}

/* 普通原地转：不带额外补偿 */
u8 CarPID_TurnAngle(float yaw_deg, s16 speed)
{
    return CarPID_TurnAngleExtra(yaw_deg, speed, 0.0f);
}

/* 精细原地转：把到位容差收紧，1~2 度的小修正才真的会转。
   普通导航转弯还是走 CarPID_TurnAngle，参数不变。 */
/* 注意：CAR_PID_TURN_USE_ENCODER=1 时，TurnAngleFine 最终仍走
   CarPID_TurnEncoderMove（固定比例位置模式）；s_turn_tol_use 等容差
   只对陀螺仪转弯模式有效，视觉对位靠摄像头多轮迭代收敛。 */
u8 CarPID_TurnAngleFine(float yaw_deg, s16 speed)
{
    u8 ok;

    ok = CarPID_TurnAngle(yaw_deg, speed);
    if (ok != 0U)
    {
        s_turn_tol_use       = 0.7f;
        s_turn_final_tol_use = 0.4f;
        s_turn_min_err_use   = 0.4f;
    }
    return ok;
}

u8 CarPID_TurnToYaw(float yaw_deg, s16 speed)
{
    float delta;

    CarPID_UpdateYaw();

    if (s_yaw_ok == 0U)
    {
        return 0U;
    }

    /* 绝对角度取最近的那个等价方向 */
    delta = CarPID_Normalize180(yaw_deg - s_yaw_cont);

    if (delta == 0.0f)
    {
        return 0U;
    }

    return CarPID_TurnAngle(delta, speed);
}

/*===================== 停止 / 状态 =====================*/
void CarPID_Stop(void)
{
    Mecanum_Stop();

    /* 只有正在跑才改状态，别把 DONE / TIMEOUT 的显示结果盖掉 */
    if (s_state == CARPID_RUNNING)
    {
        s_state      = CARPID_ABORTED;
        s_mode       = CAR_MODE_NONE;
        s_elapsed_ms = Tick_Elapsed(s_start_ms);
    }
}

CarPIDState_t CarPID_GetState(void)
{
    return s_state;
}

/* 记下起点车头对应的左右轮差（起步斜走完成后调用） */
void CarPID_HomeMark(void)
{
    float l;
    float r;

    l = 0.5f * (WheelX_GetDistanceMM(0) + WheelX_GetDistanceMM(1));
    r = 0.5f * (WheelX_GetDistanceMM(2) + WheelX_GetDistanceMM(3));
    s_home_wheel_diff = 0.5f * (r - l);
    s_home_diff_ok = 1U;
}

/* 回到起点车头还需要转多少度（逆时针为正）；0 = 不用转/没有基准 */
float CarPID_HomeTurnDeg(void)
{
    float l;
    float r;
    float diff;

    if (s_home_diff_ok == 0U)
    {
        return 0.0f;
    }

    l = 0.5f * (WheelX_GetDistanceMM(0) + WheelX_GetDistanceMM(1));
    r = 0.5f * (WheelX_GetDistanceMM(2) + WheelX_GetDistanceMM(3));
    diff = (0.5f * (r - l)) - s_home_wheel_diff;

    return -(diff * (57.29578f / CAR_PID_TURN_WHEEL_EFF_MM));
}

float CarPID_GetYaw(void)
{
    return s_yaw_cont;
}

float CarPID_GetTargetYaw(void)
{
    return s_target_yaw_display;
}

float CarPID_GetYawRel(void)
{
    return s_yaw_cont - s_yaw_start;
}

float CarPID_GetYawError(void)
{
    return s_remain_yaw;
}

float CarPID_GetTurnError(void)
{
    return s_turn_err_final;
}

/* 轮式转角（度）。标定方法：原地转 90 度，与 CarPID_GetYawRel() 对比，
   差多少调 CAR_PID_TURN_WHEEL_EFF_MM（有效半径）。 */
float CarPID_GetTurnWheelDeg(void)
{
    return s_turn_wheel_deg;
}

u8 CarPID_YawReady(void)
{
    return s_yaw_ok;
}

s32 CarPID_GetTargetMM(void)
{
    return s_target_mm;
}

s32 CarPID_GetRemainMM(void)
{
    return (s32)(s_remain_mm + 0.5f);
}

u8 CarPID_InSlowZone(void)
{
    if (s_state != CARPID_RUNNING)
    {
        return 0U;
    }

    if (s_mode == CAR_MODE_DIST)
    {
        return (s_remain_mm <= CAR_PID_SLOW_ZONE_MM) ? 1U : 0U;
    }

    if (s_mode == CAR_MODE_TURN)
    {
        return (CarPID_AbsF(s_remain_yaw) <= CAR_PID_TURN_SLOW_DEG) ? 1U : 0U;
    }

    return 0U;
}
