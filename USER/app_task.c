/**
  ******************************************************************************
  * @file    app_task.c
  * @brief   智能搬运小车主程序：A* 导航 + 原料区自动抓取 + 粗加工区三圆视觉对位
  ******************************************************************************
  * 【2026-11-10 当前版本】
  *   主模式：NAV_DEMO_ENABLE = 1，K1 启动 / 中止整条比赛路线。
  *   GRAB_SEQ_ENABLE = 0，原来的 K1 单步动作表调试路径不再参与主循环。
  *
  *   一轮流程（Nav_Task 按 s_route[] 的 10 个停靠点走）：
  *     1) 启停区 1（格点 44,3，车头 180°）出发，先向左前斜走 250mm；
  *     2) 二维码点：停车，读取二维码（模块未装时用固定任务码）；
  *     3) 原料区：Grab_Task 自动完成三轮抓取 ——
  *          SET 下发本批顺序，步进 1 回原点、舵机 1 到 70°；
  *          等机械臂稳定后发 ALL，视觉对位（只平移、不转车头）；
  *          发 GO，等 T<数字> 和新坐标回到对位点并停稳；
  *          分段执行 actions[]（2 号舵机两条已注释），
  *          段间用 001_OK / 002_OK 让摄像头切换目标；
  *          抓完把车头转回抓取前的角度；
  *     4) 粗加工区：发 RING，Place_Task 用三个圆的框中心对位 ——
  *          中间圆对准画面中心 (320,240)，两边圆连线调水平；
  *          对位完成后按 s_place_order[] 执行 3 个放置 + 3 个回收（顺序由二维码第2/4组设置）；
  *     5) 粗加工区取料 / 暂存区：目前只停车等待，动作未接；
  *     6) 回到启停区 1 结束。
  *
  *   运行中再按 K1：立刻停车、停步进、清抓取 / 放置流程状态。
  *   停车状态下按 K1：Grab_Reset() 后 Nav_Start()，从头跑整条路线。
  *
  * 【参数入口】
  *   - 搬运物料参数（舵机初始角、步进频率、视觉窗口）：文件开头【搬运物料参数】；
  *   - 抓取 / 放置对位参数：本文件【原料区自动抓取】和【粗加工区放置对位】两节；
  *   - 动作表 actions[]：main() 开头，按数组顺序由 Grab_Task 分段执行；
  *   - 底盘 PID：HARDWARE/PID/car_pid.h；
  *   - 路线和场地地图：HARDWARE/NAV/nav_route.c / nav_astar.c。
  *
  * 【保留的旧路径】
  *   KeySeq_Task() / Seq_Task() 是 2026-11-03 的 K1 单步动作表和更早的
  *   小车 PID 状态演示；当前主流程不调用，只有关闭 NAV_DEMO_ENABLE
  *   （并且打开 GRAB_SEQ_ENABLE）做旧功能调试时才会用到。
  *
  * 【屏幕】
  *   NAV 模式下显示 Nav_Show()：NAV 状态 / 第几个点 / 动作名 / 坐标和航向；
  *   NAV_DEMO_ENABLE = 0 时显示 Oled_Show() 的 PID 调试页。
  *
  * 【注意】新 IMU 上电不做校准；模块没接好时屏幕显示 IMU --，
  *   原地转会被拒绝，直线仍然可以走。
  ******************************************************************************
  */

#include "sys.h"
#include "delay.h"
#include "led.h"
#include "key.h"
#include "pwm.h"
#include "mecanum.h"
#include "oled_i2c.h"
#include "wheel_encoder.h"
#include "wheel_x42s.h"       /* 底盘四个 X42S 闭环步进：USART6 PC6/PC7 */
#include "mecanum_move.h"
#include "car_pid.h"
#include "imu.h"
#include "stepper_demo.h"
#include "stepper.h"
#include "servo.h"
#include "usart1.h"           /* 串口屏 USART1：PA9=TX / PA10=RX */
#include "uart5.h"            /* 二维码 UART5：PC12=TX / PD2=RX */
#include "maixcam.h"          /* MaixCAM2 视觉 USART3：PD8=TX / PD9=RX */
#include "nav_route.h"      /* A* 路径规划 + 场地路线执行 */
#include "tick.h"
#include <stdio.h>            /* sprintf：放置对位调试行 */
#include "app_config.h"
#include "app_task.h"

const u8    g_stepper_demo_enable  = STEPPER_DEMO_ENABLE;
const u32   g_stepper_demo_freq_hz = STEPPER_DEMO_FREQ_HZ;
const float g_stepper_demo_revs[2] = { STEPPER_DEMO_REVS_M1, STEPPER_DEMO_REVS_M2 };
const u8    g_stepper_auto_correct  = STEPPER_AUTO_CORRECT;


/*============================ 状态表 ============================*/
/* 一个"状态"就是下面这样一串步骤，步骤按数组顺序自动执行 */

/* 步骤类型 */
typedef enum
{
    STEP_DIAG = 0,  /* 45° 斜着走，车头方向不变 */
    STEP_LINE,      /* 直着走，距离为负就是后退 */
STEP_STRAFE,    /* 向右 / 向左横移，车头方向不变 */
    STEP_TURN       /* 原地转，逆时针为正 */
} SeqStepType_t;

/* 一个步骤。name 只用于屏幕第 4 行显示，最多 5 个字符 */
typedef struct
{
    const char *name;   /* 屏幕显示名，如 "DIAG" / "LINE" / "TURN" / "RIGHT" */
    u8          type;   /* SeqStepType_t */
    s16         speed;  /* 速度上限，单位 mm/s */
    float       value;  /* STEP_DIAG / STEP_LINE / STEP_STRAFE：距离 mm；STEP_TURN：角度 度 */
    u8          arg;    /* 只有 STEP_DIAG 用：1 = 向右前方，0 = 向左前方 */
} SeqStep_t;

/* 状态 1：45° 斜走一段 -> 直行一段
   斜走距离改 DIAG_DIST_MM，直行距离改 TEST_DIST_MM；
   斜走方向改 DIAG_SIDE_RIGHT（1 = 右前方，0 = 左前方）。 */
static const SeqStep_t s_state1_steps[] =
{
    { "DIAG", STEP_DIAG, DIAG_SPEED_MM_S, (float)DIAG_DIST_MM, DIAG_SIDE_RIGHT },
    { "LINE", STEP_LINE, TEST_SPEED_MM_S, (float)TEST_DIST_MM, 0U }
};

/* 状态 2：直行一段 -> 原地转 -90°（向右转）
   直行距离改 S2_LINE_DIST_MM，转角改 TURN_ANGLE_DEG。 */
static const SeqStep_t s_state2_steps[] =
{
    { "LINE", STEP_LINE, TEST_SPEED_MM_S, (float)S2_LINE_DIST_MM, 0U },
    { "TURN", STEP_TURN, TURN_SPEED_MM_S, TURN_ANGLE_DEG,         0U }
};

/* 状态表：一行一个状态，按 K1 就按这里的顺序循环。
   想加状态 3：照着上面写一个 s_state3_steps[]，再在下面加一行就行。 */
typedef struct
{
    const SeqStep_t *steps;   /* 这个状态的步骤数组 */
    u8               count;   /* 步骤数 */
} SeqDef_t;

static const SeqDef_t s_seq_defs[] =
{
    { s_state1_steps, (u8)(sizeof(s_state1_steps) / sizeof(s_state1_steps[0])) },  /* 状态 1 */
    { s_state2_steps, (u8)(sizeof(s_state2_steps) / sizeof(s_state2_steps[0])) }   /* 状态 2 */
};

#define SEQ_STATE_COUNT  ((u8)(sizeof(s_seq_defs) / sizeof(s_seq_defs[0])))

/* 当前选中的状态号（从 0 开始）。上电先置成最后一个，
   这样第一次按 K1 切到的是状态 1（下标 0） */
static u8 g_state_idx = (u8)(SEQ_STATE_COUNT - 1U);

static u8    g_step_idx   = 0U;     /* 当前跑到该状态的第几步 */
static u8    g_seq_active = 0U;     /* 1 = 这个状态的步骤还没跑完 */
static float g_step_yaw   = 0.0f;   /* 本状态内当前要保持的车头角（绝对 yaw） */

/* 步骤之间的停稳计时（非阻塞，不耽误刷屏和按键） */
static u8    g_gap_active = 0U;     /* 1 = 上一步刚走完，正在等车停稳 */
static u8    g_gap_next   = 0U;     /* 停稳后要启动的步骤号 */
static u32   g_gap_tick   = 0U;     /* 开始等停稳的时刻 */

/*============================ 小工具 ============================*/
/* LED2 闪 times 下，上电自检用。LED 是低电平点亮 */
void Demo_Blink(u8 times)
{
    u8 i;

    for (i = 0U; i < times; i++)
    {
        LED2 = 0;
        delay_ms(80);
        LED2 = 1;
        delay_ms(80);
    }
}

/* s32 取绝对值 */
static s32 Demo_Abs(s32 v)
{
    return (v < 0) ? -v : v;
}

/* 转成“乘 10 取整”的整数，给 OLED_IIC_ShowFix1 显示一位小数 */
static int Demo_Fix1(float v)
{
    return (int)((v >= 0.0f) ? (v * 10.0f + 0.5f) : (v * 10.0f - 0.5f));
}

/* 视觉坐标格式化成固定 7 个字符（第 3 行 10~16 列正好 7 格）：
       639,479 -> "639,479"
         5,23  -> "  5, 23"（左边补空格，顺手把上一次的旧字符擦掉）
   超出 0~999 的按 "---,---" 显示，宁可看出来不对，也不显示错坐标 */
static void Demo_Coord7(char *buf, s16 x, s16 y)
{
    u16 vx;
    u16 vy;

    if ((x < 0) || (x > 999) || (y < 0) || (y > 999))
    {
        buf[0] = '-'; buf[1] = '-'; buf[2] = '-'; buf[3] = ',';
        buf[4] = '-'; buf[5] = '-'; buf[6] = '-';
        buf[7] = '\0';
        return;
    }

    vx = (u16)x;
    vy = (u16)y;

    /* 先全填空格：位数少的时候左边自然留白，也擦掉上一帧留下的字符 */
    buf[0] = ' '; buf[1] = ' '; buf[2] = ' '; buf[3] = ',';
    buf[4] = ' '; buf[5] = ' '; buf[6] = ' ';
    buf[7] = '\0';

    /* x 右对齐到 0~2 列 */
    buf[2] = (char)('0' + (vx % 10U));
    vx /= 10U;
    if (vx != 0U)
    {
        buf[1] = (char)('0' + (vx % 10U));
        vx /= 10U;
        if (vx != 0U)
        {
            buf[0] = (char)('0' + vx);
        }
    }

    /* y 右对齐到 4~6 列 */
    buf[6] = (char)('0' + (vy % 10U));
    vy /= 10U;
    if (vy != 0U)
    {
        buf[5] = (char)('0' + (vy % 10U));
        vy /= 10U;
        if (vy != 0U)
        {
            buf[4] = (char)('0' + vy);
        }
    }
}

/* PID 状态 -> 屏幕第 1 行右边的 4 个字符 */
static const char *Demo_CarStateStr(CarPIDState_t st)
{
    switch (st)
    {
        case CARPID_RUNNING: return "RUN ";
        case CARPID_DONE:    return "DONE";
        case CARPID_TIMEOUT: return "TOUT";
        case CARPID_ABORTED: return "STOP";
        case CARPID_ERROR:   return "ERR ";
        default:             return "----";
    }
}

/* 拼第 4 行："S1  DIAG K1:STOP"（正好 16 个字符）
   布局：S<状态号> 3 列 + 步骤名 5 列 + 1 列空格 + 提示 7 列。
   状态号最多两位（1~99），步骤名 / 提示不够长自动补空格。 */
static void Demo_Row4(char *buf, u8 state_no, const char *name, const char *tail)
{
    u8 i = 0U;
    u8 j;

    buf[i++] = 'S';
    if (state_no >= 10U)
    {
        buf[i++] = (char)('0' + (state_no / 10U));
        buf[i++] = (char)('0' + (state_no % 10U));
    }
    else
    {
        buf[i++] = (char)('0' + state_no);
        buf[i++] = ' ';
    }

    /* 步骤名，列 4~8 */
    for (j = 0U; (j < 5U) && (name[j] != '\0'); j++)
    {
        buf[i++] = name[j];
    }
    while (j < 5U)
    {
        buf[i++] = ' ';
        j++;
    }

    buf[i++] = ' ';     /* 第 9 列分隔 */

    /* 按键提示，列 10~16 */
    for (j = 0U; (j < 7U) && (tail[j] != '\0'); j++)
    {
        buf[i++] = tail[j];
    }
    while (j < 7U)
    {
        buf[i++] = ' ';
        j++;
    }

    buf[i] = '\0';      /* 这里 i 正好是 16 */
}

/* IMU 没就绪时第 4 行显示总线扫描结果，方便判断是接线还是地址问题：
   "IMU ACK 0x23" = 这个地址有应答（VCC/GND/SCL/SDA 大概率是通的）
   "IMU NO ACK  " = 一个设备都没应答（先查供电和两根信号线） */
static void Demo_Row4Scan(char *buf, u8 addr)
{
    const char hex[] = "0123456789ABCDEF";
    const char *prefix = "IMU ACK 0x";
    u8 i = 0U;
    u8 j;

    for (j = 0U; prefix[j] != '\0'; j++)
    {
        buf[i++] = prefix[j];
    }
    buf[i++] = hex[(addr >> 4) & 0x0FU];
    buf[i++] = hex[addr & 0x0FU];
    while (i < 16U)
    {
        buf[i++] = ' ';
    }
    buf[i] = '\0';
}

/*============================ 状态流程 ============================*/
/* 取当前状态正在跑的那一步；下标越界返回 0 */
static const SeqStep_t *Seq_CurrentStep(void)
{
    if (g_state_idx >= SEQ_STATE_COUNT)
    {
        return 0;
    }
    if (g_step_idx >= s_seq_defs[g_state_idx].count)
    {
        return 0;
    }
    return &s_seq_defs[g_state_idx].steps[g_step_idx];
}

/* 某个状态第一段的距离（mm），第 2 行预览用。
   第一段是原地转就返回 0（没有距离可显示）。 */
static s32 Seq_FirstMM(u8 state_idx)
{
    const SeqStep_t *step;

    if (state_idx >= SEQ_STATE_COUNT)
    {
        return 0;
    }
    if (s_seq_defs[state_idx].count == 0U)
    {
        return 0;
    }

    step = &s_seq_defs[state_idx].steps[0];
    if (step->type == STEP_TURN)
    {
        return 0;
    }

    return Demo_Abs((s32)step->value);
}

/* 启动当前状态的第 idx 步。
   返回 1 = 已启动，0 = 参数不对 / CarPID 正在忙 */
static u8 Seq_StartStep(u8 idx)
{
    const SeqStep_t *step;
    u8 ok;

    if (g_state_idx >= SEQ_STATE_COUNT)
    {
        return 0U;
    }
    if (idx >= s_seq_defs[g_state_idx].count)
    {
        return 0U;
    }

    step       = &s_seq_defs[g_state_idx].steps[idx];
    g_step_idx = idx;

    if (step->type == STEP_TURN)
    {
        /* 原地转：【不要】提前 SetNextYawTarget。
           那个值是给直行锁定航向用的，转弯时会被当成起点，角度就转错了 */
        ok = CarPID_TurnAngle(step->value, step->speed);
        if (ok != 0U)
        {
            /* 转完以后车头就在这个角度上，后面直行 / 后退照它走 */
            g_step_yaw += step->value;
        }
    }
    else
    {
        /* 直行 / 斜走：锁住本状态当前的车头角度。
           斜走留下的几度误差，后面的直行会朝这个角度纠回来 */
        CarPID_SetNextYawTarget(g_step_yaw);

        if (step->type == STEP_DIAG)
        {
            ok = CarPID_DriveDiagonal((s32)step->value, step->speed, step->arg);
        }
        else if (step->type == STEP_STRAFE)
        {
            /* 横移：值为正向右，为负向左，车头方向保持不变 */
            ok = CarPID_StrafeDistance((s32)step->value, step->speed);
        }
        else
        {
            ok = CarPID_DriveDistance((s32)step->value, step->speed);
        }
    }

    if (ok == 0U)
    {
        g_seq_active = 0U;
        return 0U;
    }

    return 1U;
}

/* 启动当前状态：从第 1 步开始，记录起步时的车头方向。
   返回 1 = 第一步已经启动，0 = 启动失败 */
u8 Seq_Start(void)
{
    /* 本状态里所有直行 / 斜走都以 g_step_yaw 为目标航向。
       中途有转弯时，Seq_StartStep() 会把它加上转角更新成新的车头，
       所以转弯后的直行 / 后退会朝新方向走，不会转回原来的角度 */
    g_step_yaw = CarPID_GetYaw();

    g_step_idx   = 0U;
    g_seq_active = 1U;
    g_gap_active = 0U;

    if (Seq_StartStep(0U) == 0U)
    {
        g_seq_active = 0U;
        return 0U;
    }

    return 1U;
}

/* 上一步刚走完（DONE）先等车停稳，再自动接下一步；整个状态跑完就停下。
   CarPID 的 DONE 会一直保持，所以必须靠 g_seq_active 记住是否已经处理过。
   【为什么要等】发停车命令以后轮子还会滑 0.1~0.2 圈，车也还在动。
   这时候马上发下一步，四个轮子起步快慢不一样，车头会先歪一下；
   等 0.4 秒车完全停住了再起步，下一段才是从静止干干净净开始的。 */
void Seq_Task(void)
{
    CarPIDState_t st;
    u8 next;

    if (g_seq_active == 0U)
    {
        return;
    }

    st = CarPID_GetState();

    if (st == CARPID_DONE)
    {
        next = (u8)(g_step_idx + 1U);

        if (next >= s_seq_defs[g_state_idx].count)
        {
            g_seq_active = 0U;      /* 这个状态的所有步骤都做完了 */
            g_gap_active = 0U;
            g_step_idx   = 0U;
            return;
        }

        /* 第一步：只记下"该走下一步了"和时刻，然后回去继续刷屏、
           继续跑主循环，不许在这里 delay 卡住 */
        if (g_gap_active == 0U)
        {
            g_gap_active = 1U;
            g_gap_next   = next;
            g_gap_tick   = Tick_Get();
            return;
        }

        /* 停够时间了：启动下一步 */
        if (Tick_Elapsed(g_gap_tick) >= SEQ_STEP_GAP_MS)
        {
            g_gap_active = 0U;
            Seq_StartStep(g_gap_next);
        }
    }
    else if ((st == CARPID_ABORTED) || (st == CARPID_TIMEOUT) ||
             (st == CARPID_ERROR))
    {
        g_seq_active = 0U;
        g_step_idx   = 0U;
    }
}

/* 刷新一屏
   force = 1 时全部重画；force = 0 时只在状态变化时重画第 1、4 行，
   第 2、3 行每次都更新。
   驱动现在按页连续写（列地址自动递增），整屏只要几毫秒；
   仍然按 OLED_PERIOD_MS 的节拍调用，免得每圈都把主循环占住 */
/* 二维码数据显示时长见文件开头【搬运物料参数】里的 QR_OLED_HOLD_MS */
u8  s_qr_oled_active = 0U;
u32 s_qr_oled_tick   = 0U;

void Oled_Show(u8 force)
{
    static u8 drawn_st     = 0xFFU;  /* 上次画过的 PID 状态，0xFF = 还没画过 */
    static u8 drawn_yawok  = 0xFFU;  /* 上次的航向环就绪标志 */
    static u8 drawn_cal    = 0xFFU;  /* 上次的“上电静止校准中”标志 */
    static u8 drawn_state  = 0xFFU;  /* 上次的状态号 */
    static u8 drawn_step   = 0xFFU;  /* 上次的步骤号 */
    static u8 drawn_active = 0xFFU;  /* 上次的“流程还在跑”标志 */
    char row4[17];
    u8  yawok;
    u8  cal;
    u8  next_state;
    CarPIDState_t st;
    const SeqStep_t *step;
    s32 target_abs;
    s32 remain;
    s32 walked;
    float yaw_now;

    st    = CarPID_GetState();
    yawok = CarPID_YawReady();
    cal   = IMU_IsCalibrating();

    /* 第 1 行：标题 + 状态 + IMU 状态；第 4 行：步骤和按键提示。
       这些没变就不重画，省 I2C 时间 */
    if ((force != 0U) || ((u8)st != drawn_st) ||
        (yawok != drawn_yawok) ||
        (cal != drawn_cal) ||
        (g_state_idx != drawn_state) || (g_step_idx != drawn_step) ||
        (g_seq_active != drawn_active))
    {
        drawn_st     = (u8)st;
        drawn_yawok  = yawok;
        drawn_cal    = cal;
        drawn_state  = g_state_idx;
        drawn_step   = g_step_idx;
        drawn_active = g_seq_active;

        OLED_IIC_ShowString(1, 1, "PID ");
        OLED_IIC_ShowString(1, 6, Demo_CarStateStr(st));

        /* 第 1 行右边：航向环到底有没有在工作，一眼就能看出来 */
        if (yawok == 0U)
        {
            OLED_IIC_ShowString(1, 10, "IMU -- ");
        }
        else if (cal != 0U)
        {
            OLED_IIC_ShowString(1, 10, "IMU CAL");   /* 上电静止校准中 */
        }
        else
        {
            OLED_IIC_ShowString(1, 10, "IMU OK ");
        }

        if (s_qr_oled_active == 0U)
        {
        if (yawok == 0U)
        {
            if (g_imu_scan_addr != 0U)
            {
                Demo_Row4Scan(row4, g_imu_scan_addr);
                OLED_IIC_ShowString(4, 1, row4);
            }
            else
            {
                OLED_IIC_ShowString(4, 1, "IMU NO ACK      ");
            }
        }
        else if (st == CARPID_RUNNING)
        {
            /* 正在跑：显示状态号 + 当前步骤 + 停车提示 */
            step = Seq_CurrentStep();
            Demo_Row4(row4, (u8)(g_state_idx + 1U),
                      (step != 0) ? step->name : "STEP", "K1:STOP");
            OLED_IIC_ShowString(4, 1, row4);
        }
        else if ((st == CARPID_DONE) && (g_seq_active == 0U))
        {
            /* 整个状态跑完：再按 K1 切下一个状态 */
            Demo_Row4(row4, (u8)(g_state_idx + 1U), "DONE", "K1:NEXT");
            OLED_IIC_ShowString(4, 1, row4);
        }
        else if (g_gap_active != 0U)
        {
            /* 上一步走完了，正在等车停稳，停够自动接下一步 */
            Demo_Row4(row4, (u8)(g_state_idx + 1U), "WAIT", "SETTLE ");
            OLED_IIC_ShowString(4, 1, row4);
        }
        else
        {
            /* 还没发车 / 刚停车：显示下一次按键要跑的状态号 */
            next_state = (u8)((g_state_idx + 1U) % SEQ_STATE_COUNT);
            Demo_Row4(row4, (u8)(next_state + 1U), "READY", "K1:GO");
            OLED_IIC_ShowString(4, 1, row4);
        }
        }
    }

    /* 第 2 行：已走 / 剩余。ShowSignedNum 是“符号 + Length 位数字”，
       所以 Length = 4 占 5 个字符（列 4~8 和 12~16），正好对齐 */
    target_abs = Demo_Abs(CarPID_GetTargetMM());
    remain     = CarPID_GetRemainMM();

    if ((st == CARPID_IDLE) && (target_abs == 0))
    {
        /* 上电还没跑过：显示第一次按键要跑的那个状态的第一段距离 */
        next_state = (u8)((g_state_idx + 1U) % SEQ_STATE_COUNT);
        remain     = Seq_FirstMM(next_state);
    }

    walked = target_abs - remain;
    if (walked < 0)
    {
        walked = 0;
    }

    OLED_IIC_ShowString   (2, 1,  "NOW");
    OLED_IIC_ShowSignedNum(2, 4,  (int)walked, 4U);
    OLED_IIC_ShowString   (2, 9,  "REM");
    OLED_IIC_ShowSignedNum(2, 12, (int)remain, 4U);

    /* 第 3 行：IMU 实时的绝对 yaw 角（度）。
       一直显示传感器解算出来的角度，按 K1 起步也不会归零；
       起步时车头就锁定按下按键那一刻的这个角度直行 / 斜走。 */
    yaw_now = CarPID_GetYaw();

    OLED_IIC_ShowString(3, 1, "YAW");
    OLED_IIC_ShowFix1  (3, 4, Demo_Fix1(yaw_now), 6U);

    /* 第 3 行右侧 7 格（10~16 列）：MaixCAM2 传来的目标中心坐标。
       NO CAM = 一秒内一行都没收到（没接线 / 波特率不对 / 摄像头没跑）；
       NO TGT = 有数据，但画面里没识别到目标（收到的是 "0,0"）；
       否则显示 "x,y"，就是 640x480 画面里检测框的中心，原点在左上角 */
    if (MaixCAM_Online() == 0U)
    {
        OLED_IIC_ShowString(3, 10, "NO CAM ");
    }
    else if (MaixCAM_HasTarget() == 0U)
    {
        OLED_IIC_ShowString(3, 10, "NO TGT ");
    }
    else
    {
        char coord[8];
        s16  cam_x;
        s16  cam_y;

        MaixCAM_GetCoord(&cam_x, &cam_y);
        Demo_Coord7(coord, cam_x, cam_y);
        OLED_IIC_ShowString(3, 10, coord);
    }
}

/*============================ 二维码任务 ============================*/
u8  s_qr_ok        = 0U;     /* 1 = 上电能和模块通讯 */
static u8  s_qr_boot_done = 0U;     /* 1 = 开机提示已经补发过 */
static u8  s_qr_manual_done = 0U;  /* 1 = 已识别到二维码并切到手动模式 */
u32 s_qr_boot_tick = 0U;

/* QL3301L 走 UART5：收到一行（比如 341+231+451+123）就发到串口屏的 t0 控件。
   QR_GetLine() 会先丢掉模块对命令的 7 字节应答，只返回扫到的 ASCII 行。
   USART1_SendDataFrame() 会在第 2 个 '+' 后面插 反斜杠+r，分成两行，
   再按 t0.txt="..." + FF FF FF 发；OLED 第 4 行显示原始一行，保持 8 秒。
   模块结束符设成 CR、CRLF 或没有都行（没有时靠 30ms 空闲断帧）。 */
/* 把二维码数据写到 OLED 第 4 行（16 个字符，短的补空格） */
/* 二维码 4 组三位数：第 1 组=第一批颜色顺序，第 2 组=第一批放置位置，
   第 3 组=第二批颜色顺序，第 4 组=第二批放置位置（用 + 分隔） */
static char s_qr_g[4][4];

/* 把 "452+321+254+312" 拆成 4 组，每组最多 3 位数字 */
void QR_ParseGroups(const char *line)
{
    u8 g = 0U;
    u8 n = 0U;
    u8 i;

    for (i = 0U; i < 4U; i++)
    {
        s_qr_g[i][0] = '\0';
    }

    for (i = 0U; (line[i] != '\0') && (g < 4U); i++)
    {
        if (line[i] == '+')
        {
            s_qr_g[g][n] = '\0';
            g++;
            n = 0U;
        }
        else if ((line[i] >= '0') && (line[i] <= '9') && (n < 3U))
        {
            s_qr_g[g][n] = line[i];
            n++;
        }
    }

    if (g < 4U)
    {
        s_qr_g[g][n] = '\0';
    }
}

void QR_OledShow(const char *line)
{
    char buf[17];
    u8 i;

    for (i = 0U; (i < 16U) && (line[i] != '\0'); i++)
    {
        buf[i] = line[i];
    }
    for (; i < 16U; i++)
    {
        buf[i] = ' ';
    }
    buf[16] = '\0';

    OLED_IIC_ShowString(4, 1, buf);
}

/* 只把 4 组二维码数字和 + 发给串口屏，去掉模块前缀/引号/控制字符 */
static void QR_SendScreen(const char *line)
{
    char out[32];
    u8 n = 0U;
    u8 g;
    u8 k;

    for (g = 0U; g < 4U; g++)
    {
        if (s_qr_g[g][0] == '\0')
        {
            continue;
        }
        if ((n > 0U) && (n < (u8)(sizeof(out) - 1U)))
        {
            out[n] = '+';
            n++;
        }
        for (k = 0U; (s_qr_g[g][k] != '\0') && (n < (u8)(sizeof(out) - 1U)); k++)
        {
            out[n] = s_qr_g[g][k];
            n++;
        }
    }

    if (n == 0U)
    {
        for (k = 0U; (line[k] != '\0') && (n < (u8)(sizeof(out) - 1U)); k++)
        {
            if (((line[k] >= '0') && (line[k] <= '9')) || (line[k] == '+'))
            {
                out[n] = line[k];
                n++;
            }
        }
    }

    out[n] = '\0';
    if (n > 0U)
    {
        /* 任务码优先显示：解除临时锁定发出去，然后锁住 t0，
           后面雷达障碍方格、抓取调试行都不允许再覆盖任务码。 */
        USART1_LockTxt(0U);
        USART1_SendDataFrame(out);   /* 第 2 个 + 后插入 
，TJC 文本控件换行 */
        USART1_LockTxt(1U);
    }
}

/* 串口屏强制显示当前任务码并锁住：二维码区过后保持任务码，
   不再让雷达方格/抓取调试覆盖。限频 500ms，避免刷屏队列塞满。 */
void QR_TaskCodeShow(void)
{
    static u32 s_tick = 0U;
    char out[32];
    u8 n = 0U;
    u8 g;
    u8 k;

    if ((s_tick != 0U) && (Tick_Elapsed(s_tick) < 500U))
    {
        return;
    }
    s_tick = Tick_Get();

    for (g = 0U; g < 4U; g++)
    {
        if (s_qr_g[g][0] == '\0')
        {
            continue;
        }
        if ((n > 0U) && (n < (u8)(sizeof(out) - 1U)))
        {
            out[n] = '+';
            n++;
        }
        for (k = 0U; (s_qr_g[g][k] != '\0') && (n < (u8)(sizeof(out) - 1U)); k++)
        {
            out[n] = s_qr_g[g][k];
            n++;
        }
    }
    out[n] = '\0';

    if (n > 0U)
    {
        USART1_LockTxt(0U);
        USART1_SendDataFrame(out);
        USART1_LockTxt(1U);
    }
}

/* 从扫码行里解析任务码：按 + 分成段，每段取最后 3 位数字，
   连续 4 段都够 3 位数字就视为任务码（允许前面带 Code ID/前缀等）。
   找不到返回 0，原任务码保持不变。 */
static u8 QR_ParseTaskLine(const char *line)
{
    char groups[4][4];
    char last3[3];
    u8 ng = 0U;
    u8 run = 0U;
    u8 i;
    char c;

    for (i = 0U; ; i++)
    {
        c = line[i];

        if ((c >= '0') && (c <= '9'))
        {
            if (run < 3U)
            {
                last3[run] = c;
            }
            else
            {
                last3[0] = last3[1];
                last3[1] = last3[2];
                last3[2] = c;
            }
            run++;
        }
        else if ((c == '+') || (c == '\0'))
        {
            if (run >= 3U)
            {
                if (ng < 4U)
                {
                    groups[ng][0] = last3[0];
                    groups[ng][1] = last3[1];
                    groups[ng][2] = last3[2];
                    groups[ng][3] = '\0';
                    ng++;
                }
            }
            else
            {
                ng = 0U;
            }
            run = 0U;

            if (ng == 4U)
            {
                u8 g;
                u8 k;
                for (g = 0U; g < 4U; g++)
                {
                    for (k = 0U; k < 4U; k++)
                    {
                        s_qr_g[g][k] = groups[g][k];
                    }
                }
                return 1U;
            }
            if (c == '\0')
            {
                break;
            }
        }
        else
        {
            /* 引号、空格等非任务码字符忽略，不打断本段数字 */
        }
    }
    return 0U;
}

void QR_Task(void)
{
    static char line[96];

    /* 二维码数据在 OLED 第 4 行显示 8 秒，时间到恢复原来的状态行 */
    if ((s_qr_oled_active != 0U) && (Tick_Elapsed(s_qr_oled_tick) >= QR_OLED_HOLD_MS))
    {
        s_qr_oled_active = 0U;
        Oled_Show(1U);
    }

    /* 屏上电比单片机慢，开机 1 秒后再补发一次识别结果 */
    if ((s_qr_boot_done == 0U) && (Tick_Elapsed(s_qr_boot_tick) >= 1000U))
    {
        USART1_SendTxt((s_qr_ok != 0U) ? "QR OK" : "QR FAIL");
        s_qr_boot_done = 1U;
    }

    if (QR_GetLine(line, (int)sizeof(line)) > 0)
    {
        if (QR_ParseTaskLine(line) == 0U)
        {
            return;                 /* 行内没有完整任务码：丢弃，保留原任务码 */
        }
        s_qr_boot_done   = 1U;      /* 已经有扫码数据，别再拿开机提示盖掉 */
        s_qr_oled_active = 1U;
        s_qr_oled_tick   = Tick_Get();
        QR_OledShow(line);          /* OLED 第 4 行显示扫码数据 */
        if (s_qr_manual_done == 0U)
        {
            QR_SetMode(QR_MODE_MANUAL);   /* 识别到二维码后转手动，关闭自动扫描省电 */
            s_qr_manual_done = 1U;
        }
        else
        {
            /* 已切过手动还收到码：模块多半掉电复位回了连续扫描，
               再压回手动，减少它反复扫描的电流，避免越掉电越重启 */
            QR_SetMode(QR_MODE_MANUAL);
        }
        QR_SendScreen(line);
        Nav_QrReady();              /* 扫到二维码立刻结束二维码位停站 */
    }
}

/*============================ 动作表执行 ============================*/
/* actions[] 在 main() 里，格式 { 动作类型, 数值 }：
 *   舵机数值是目标角度（度），步进数值是圈数（负值=反转）。
 * 现在由 Grab_Task() 分段执行；旧的 K1 单步路径（KeySeq_Task）保留，
 * 但不在 NAV 主流程里。增删动作时要同步改 Grab_Task 里的分段下标。
 */


static u8 s_seq_step = 0U;     /* 当前执行到 actions[] 的第几步 */
static u8 s_seq_pass = 0U;     /* 当前是第几轮，0 开始 */
static u8 s_seq_done = 0U;     /* 1 = 3 轮已跑完，K1 不再动作 */
float s_servo2_deg = 0.0f;      /* 2 号当前指令角，用于相对动作 */
u8 s_servo2_deg_valid = 0U;     /* 1 = s_servo2_deg 已初始化 */

/* 视觉触发的自动序列状态：
   0 = 还没到第 3 步；
   1 = 第 3～13 步执行中；
   2 = 已发 001_OK，等摄像头切到第 2 个目标（T<数字>）；
   3 = 第 14～24 步执行中；
   4 = 已发 002_OK，等摄像头切到第 3 个目标（T<数字>）；
   5 = 第 25～34 步执行中；
   6 = 全部跑完，保持不动 */
static u8  s_vision_stage    = 0U;
static u8  s_vision_seq_idx  = 0U;     /* 本段下一次要执行的下标 */
static u8  s_vision_seq_end  = 0U;     /* 本段最后一条动作的下标（含） */
static u8  s_vision_gap_on   = 0U;     /* 1 = 舵机动作后正在等 VISION_SERVO_GAP_MS */
static u32 s_vision_gap_tick = 0U;     /* 舵机间隔的起点 */

/* 执行 actions[] 里的一条动作。普通按 K1 和下面的视觉自动执行都调它 */
static void KeySeq_DoAction(const SeqParams_t *p, const SeqAction_t *a)
{
    switch (a->kind)
    {
        case ACT_SERVO1:
            Servo_SetAngle(SERVO_1, a->value);
            break;

        case ACT_SERVO2:
        case ACT_SERVO2_REL:
            /* 2 号舵机现在只用于雷达扫描，抓取/放置动作表一律不控制它 */
            (void)p;
            break;

        case ACT_SERVO3:
        {
            float ang = a->value;

            if (ang < GRAB_SERVO3_CLOSE_DEG)
            {
                ang = GRAB_SERVO3_CLOSE_DEG;
            }
            Servo_SetAngle(SERVO_3, ang);
            break;
        }

        case ACT_STEPPER1:
        {
            u32 freq = GRAB_STEP1_FREQ_HZ;

            /* 上升用 11000Hz；下降时大行程才降速防震，短行程保持 10000Hz */
            if (a->value > 0.0f)
            {
                freq = GRAB_STEP1_FREQ_UP_HZ;
            }
            else if (a->value <= -GRAB_STEP1_LONG_REVS)
            {
                freq = GRAB_STEP1_FREQ_LONG_HZ;
            }
            (void)Stepper_TurnRevs(STEPPER_AXIS_1, a->value, freq, 0);
            break;
        }

        case ACT_STEPPER2:
            (void)Stepper_TurnRevs(STEPPER_AXIS_2, a->value, p->step_freq_hz, 0);
            break;

        default:
            break;
    }
}

/* 一条动作执行完，把序列指针往后推一格；到表尾就回到第 5 步并记一轮 */
static void KeySeq_Advance(u8 count)
{
    s_seq_step++;
    if (s_seq_step >= count)
    {
        s_seq_step = SEQ_LOOP_START;   /* 前 4 下只跑一次，之后从第 5 下循环 */
        s_seq_pass++;
        if (s_seq_pass >= SEQ_PASS_COUNT)
        {
            s_seq_done = 1U;    /* 第一轮 + 再循环 2 轮跑完，以后 K1 不再动作 */
        }
    }
}

/* 视觉坐标是否进入第 3、4 步的触发窗口：x = 340±15，y = 255±10 */
static u8 KeySeq_VisionAtTarget(void)
{
    s16 cx;
    s16 cy;

    if (MaixCAM_HasTarget() == 0U)
    {
        return 0U;
    }

    MaixCAM_GetCoord(&cx, &cy);

    if ((cx < (VISION_TARGET_X - VISION_TOL_X)) ||
        (cx > (VISION_TARGET_X + VISION_TOL_X)) ||
        (cy < (VISION_TARGET_Y - VISION_TOL_Y)) ||
        (cy > (VISION_TARGET_Y + VISION_TOL_Y)))
    {
        return 0U;
    }

    return 1U;
}

/* 返回 1 = 这次短按已经被动作表消费；0 = 没有按键 */
u8 KeySeq_Task(const SeqParams_t *p,
                      const SeqAction_t *actions, u8 count)
{
    /* 3 轮跑完：强制停两个步进，仍然吞掉 K1，避免下面小车的 K1 逻辑接管 */
    if (s_seq_done != 0U)
    {
        Stepper_Stop(STEPPER_AXIS_1);
        Stepper_Stop(STEPPER_AXIS_2);
        if (KEY_Scan(0) == WKUP_PRES)
        {
            return 1U;
        }
        return 0U;
    }

    if (count == 0U)
    {
        return (KEY_Scan(0) == WKUP_PRES) ? 1U : 0U;
    }

    if (s_seq_step >= count)
    {
        s_seq_step = SEQ_LOOP_START;   /* 防止越界，回到循环体开头 */
    }

    /* ---------- 视觉触发的自动序列（一次只执行一条动作） ----------
       段 1：第 3～13 步   （下标 2～12）
       段 2：第 14～24 步  （下标 13～23）
       段 3：第 25～34 步  （下标 24～33）
       每条动作单独执行：步进动作 Stepper_TurnRevs 内部阻塞，转完才返回；
       舵机动作只发指令，后面额外等 VISION_SERVO_GAP_MS（0.35 秒）。
       序列期间按 K1 仍然会被吞掉。 */
    if ((s_vision_stage == 1U) || (s_vision_stage == 3U) || (s_vision_stage == 5U))
    {
        /* 上一条是舵机：等够间隔再往下走 */
        if (s_vision_gap_on != 0U)
        {
            if (Tick_Elapsed(s_vision_gap_tick) < VISION_SERVO_GAP_MS)
            {
                if (KEY_Scan(0) == WKUP_PRES)
                {
                    return 1U;
                }
                return 0U;
            }
            s_vision_gap_on = 0U;
        }

        if (s_vision_seq_idx > s_vision_seq_end)
        {
            /* 本段跑完：按阶段发消息或收尾 */
            if (s_vision_stage == 1U)
            {
                MaixCAM_ClearTargetSwitched();  /* 只认 001_OK 之后的新 T 行 */
                MaixCAM_SendString("001_OK\n");
                s_vision_stage = 2U;            /* 等摄像头切到第 2 个目标 */
            }
            else if (s_vision_stage == 3U)
            {
                MaixCAM_ClearTargetSwitched();
                MaixCAM_SendString("002_OK\n");
                s_vision_stage = 4U;            /* 等摄像头切到第 3 个目标 */
            }
            else
            {
                s_vision_stage = 6U;            /* 第 25～34 步跑完，保持不动 */
            }

            return 1U;
        }

        {
            u8 kind = actions[s_vision_seq_idx].kind;

            KeySeq_DoAction(p, &actions[s_vision_seq_idx]);
            KeySeq_Advance(count);
            s_vision_seq_idx++;

            if ((kind == ACT_SERVO1) || (kind == ACT_SERVO3))
            {
                s_vision_gap_on   = 1U;
                s_vision_gap_tick = Tick_Get();
            }
        }

        return 1U;
    }

    /* ---------- 等摄像头切换目标 ----------
       先等 T<数字> 确认（摄像头收到 001_OK / 002_OK 后才会发），
       再看新目标的坐标有没有进入窗口。这样上一件物品的旧坐标
       即使还在缓冲区里，也不会误触发下一段动作。 */
    if ((s_vision_stage == 2U) || (s_vision_stage == 4U))
    {
        if ((MaixCAM_TargetSwitched() != 0U) && (KeySeq_VisionAtTarget() != 0U))
        {
            if (s_vision_stage == 2U)
            {
                s_vision_seq_idx = 13U;     /* 第 14 步 */
                s_vision_seq_end = 23U;     /* 第 24 步 */
                s_vision_stage   = 3U;
            }
            else
            {
                s_vision_seq_idx = 24U;     /* 第 25 步 */
                s_vision_seq_end = 33U;     /* 第 34 步（第 26 步后重复第 5～12 步） */
                s_vision_stage   = 5U;
            }

            s_vision_gap_on = 0U;
            return 1U;
        }

        if (KEY_Scan(0) == WKUP_PRES)
        {
            return 1U;
        }
        return 0U;
    }

    /* ---------- 全部动作跑完：保持 ---------- */
    if (s_vision_stage >= 6U)
    {
        if (KEY_Scan(0) == WKUP_PRES)
        {
            return 1U;
        }
        return 0U;
    }

    /* ---------- 第一次视觉触发（第 3 步之前） ----------
       走到第 3 步（下标 2）时不再靠 K1 推进：停在原地等 MaixCAM 坐标进入
       (340,255)±(15,10) 的窗口，到位后启动段 1（第 3～13 步）。
       等待期间按 K1 会被吞掉并返回 1，避免落到 main 里小车的 K1 逻辑。 */
    if ((s_seq_step == 2U) && (count > 33U))
    {
        if (KeySeq_VisionAtTarget() == 0U)
        {
            if (KEY_Scan(0) == WKUP_PRES)
            {
                return 1U;
            }
            return 0U;
        }

        /* 到位：启动段 1，从下标 2（第 3 步）开始，一次一条 */
        (void)KEY_Scan(0);
        s_vision_stage   = 1U;
        s_vision_seq_idx = 2U;
        s_vision_seq_end = 12U;
        s_vision_gap_on  = 0U;

        return 1U;
    }

    if (KEY_Scan(0) != WKUP_PRES)
    {
        return 0U;
    }

    KeySeq_DoAction(p, &actions[s_seq_step]);
    KeySeq_Advance(count);

    return 1U;
}


/*============================ 原料区自动抓取 ============================*/
/* 到原料区后自动完成一整轮抓取：
   1) 先做动作表第 1、2 条（步进 1 回原点、舵机 1 到 70°）
   2) 等物料停稳，按视觉坐标小幅挪车对位（只在物料静止时动）：
        物料偏上 -> 向右平移，偏下 -> 向左平移
        物料偏左 -> 后退，    偏右 -> 前进
   3) 对好位后自动执行第一段，然后发 "001_OK"
   4) 等摄像头切到第 2 个目标，执行第二段，发 "002_OK"
   5) 等第 3 个目标，执行第三段（含收尾动作），结束
   抓取期间 K1 由主循环处理，按一下立刻停车退出。 */

/* 抓取/放置的可调参数都在 USER/app_config.h（GRAB_ / PLACE_ 开头）。 */
static const u8 s_place_order_default[3] = { 2U, 3U, 1U };
static u8 s_place_order[3] = { 2U, 3U, 1U };  /* 由二维码第 2/4 组覆盖 */

/* 用二维码第 2 组/第 4 组设置本轮放置顺序；格式 3 位，只能是 1/2/3 且不重复 */
static void Place_LoadQR(u8 round)
{
    const char *src;
    u8 tmp[3];
    u8 i;
    u8 j;
    u8 ok = 1U;

    src = (round == 0U) ? s_qr_g[1] : s_qr_g[3];

    for (i = 0U; i < 3U; i++)
    {
        if ((src[i] < '1') || (src[i] > '3'))
        {
            ok = 0U;
            break;
        }
        tmp[i] = (u8)(src[i] - '0');
    }

    if (ok != 0U)
    {
        for (i = 0U; i < 3U; i++)
        {
            for (j = (u8)(i + 1U); j < 3U; j++)
            {
                if (tmp[i] == tmp[j])
                {
                    ok = 0U;
                }
            }
        }
    }

    if (ok == 0U)
    {
        for (i = 0U; i < 3U; i++)
        {
            s_place_order[i] = s_place_order_default[i];
        }
        return;
    }

    for (i = 0U; i < 3U; i++)
    {
        s_place_order[i] = tmp[i];
    }
}

/* 第二轮暂存区对位：第一轮放在 2 号圆环上的物料编号。
   第一轮抓取顺序 = 二维码第 1 组，放置到圆环的顺序 = 第 2 组：
   第 i 个抓到的物料放到 圆环 s_place_order[i]，所以找到第 2 组里
   圆环 2 的位置 i，对应第 1 组第 i 位就是圆环 2 上的物料编号。 */
char Place_Store2MaterialDigit(void)
{
    const char *grab  = s_qr_g[0];
    const char *place = s_qr_g[1];
    u8 i;

    for (i = 0U; i < 3U; i++)
    {
        if ((place[i] == '2') && (grab[i] >= '1') && (grab[i] <= '5'))
        {
            return grab[i];
        }
    }
    return '2';     /* 解析不到时按 2 号（黄色）兜底 */
}

typedef enum
{
    GRAB_IDLE = 0,
    GRAB_SETUP_STEP,
    GRAB_SETUP_STEP2,
    GRAB_SETUP_STEP2B,      /* 第二次原料区：只补一步 2 号步进 +2.0 圈 */
    GRAB_SETUP_SERVO3,
    GRAB_SETUP_SERVO,
    GRAB_ARM_SETTLE,
    GRAB_ALIGN,
    GRAB_RUN,
    GRAB_WAIT_SWITCH,
    GRAB_TURN_BACK,
    GRAB_DONE
} GrabState_t;

static u8  s_grab_state = GRAB_IDLE;
/* 原料区抓取舵机缓动状态：由 TIM7 的 1ms 中断驱动更新，避免主循环慢导致一卡一卡 */
static volatile u8    s_grab_srv_active = 0U;
static volatile u8    s_grab_srv_id = 0U;
static volatile float s_grab_srv_from = 0.0f;
static volatile float s_grab_srv_to = 0.0f;
static volatile u32   s_grab_srv_tick = 0U;
static volatile u32   s_grab_srv_dur_ms = 0U;
static u8             s_grab_srv_wait_gap = 0U;  /* 主循环：缓动刚完成要重新开始算停稳间隔 */
static void Grab_ServoStep1ms(void);
static u8  s_grab_openloop;   /* 1 = 测试模式：跳过视觉对位/切目标等待，动作表连续跑 */
static u8  s_grab_seg;          /* 0/1/2 = 第几段 */
static u8  s_grab_idx;          /* 当前动作下标 */
static u8  s_grab_end;          /* 本段最后一个动作下标 */
static u8  s_grab_busy;         /* 1 = 正在等步进转完 / 舵机间隙 */
static u8  s_grab_axis;         /* 1 = 轴 1，2 = 轴 2，0 = 舵机 */
static u32 s_grab_tick;         /* 舵机等待计时 */
static u32 s_grab_servo_gap_ms = VISION_SERVO_GAP_MS;   /* 本次舵机动作等多久 */
static s16 s_still_x;           /* 静止判定的基准坐标 */
static s16 s_still_y;
static u32 s_still_tick;
static u32 s_still_frame;        /* 上一次参与停稳判断的摄像头帧号 */
static u8  s_still_confirmed;    /* 1 = 已经确认过一次停稳，后续用快速确认 */
static u8  s_still_init;
static u8  s_align_moves;       /* 本轮已经修正了几次 */
static u8  s_grab_count;        /* 第几次到原料区抓取（0=第一次） */
static char s_grab_order[4];   /* 本轮二维码顺序，摄像头重启后要重发 SET */
static u8  s_align_gain;        /* 修正增益（%），误差不缩小就减半 */
static u8  s_align_have_last;   /* 1 = 本轮对位见过物块坐标 */
static s32 s_align_last_err;    /* 最后一次看到物块时的误差（像素） */
static u32 s_align_last_tick;   /* 最后一次看到物块的时刻 */
static s16 s_align_last_x;      /* 最后一次看到的物块坐标 */
static s16 s_align_last_y;
static s16 s_grab_ref_x;        /* 对位完成时的物块坐标（抓取触发点） */
static s16 s_grab_ref_y;
static u8  s_grab_ref_ok;       /* 1 = 触发点有效 */
static u8  s_soft_active;      /* 1 = 目标在宽松窗口里，开始计时 */
static u32 s_soft_tick;
static u8  s_grab_dbg_state; /* 0=无目标 1=不在窗口 2=等停稳 3=停稳通过，仅调试 */
static u8  s_ref_in_active;    /* 1 = 物块已在紧窗口内，开始持续计时 */
static u32 s_ref_in_tick;
static u32 s_ref_in_frames;    /* 紧窗口计时最后处理的摄像头帧号 */

static u8  s_place_started;    /* 0 = 刚到放置点，还没初始化 */
u8  s_ring_mode;        /* 1 = 已让摄像头进入找圆模式（只在粗加工区用） */
u32 s_ring_tick;        /* RING 心跳重发计时：摄像头重启后能自动恢复找圆 */
static u8  s_place_moves;      /* 已经修正了几次 */
static u32 s_place_start_tick; /* 进入放置点的时刻（等圆超时用） */
static u32 s_place_frames;     /* 上一次处理的圆坐标行数 */
static u32 s_place_last_circle_tick; /* 上一次收到有效圆环帧的时刻 */
static s32 s_place_prev_tilt;  /* 上一次转向前的倾角（判断方向对不对） */
static u8  s_place_have_prev;
static s16 s_place_turn_dir;   /* 转向修正的方向：+1 / -1 */
static s32 s_place_prev_y;     /* 上一次 y 修正前的误差（带符号） */
static s32 s_place_prev_x;     /* 上一次 x 修正前的误差（带符号） */
static float s_place_prev_ang; /* 上一次转角修正前的图像角度（带符号） */
static s16 s_place_y_dir;      /* y 修正方向：+1 / -1，走反了自动翻 */
static s16 s_place_x_dir;      /* x 修正方向：+1 / -1，走反了自动翻 */
static u8  s_place_have_y;     /* 1 = 有上一次 y 误差记录 */
static u8  s_place_have_x;     /* 1 = 有上一次 x 误差记录 */
static u8  s_place_last_axis;  /* 上一次做的是哪个轴：1=转角 2=y 3=x 0=还没做 */
static float s_place_gain_y;   /* 实测的“像素 -> 毫米”（y 轴），越纠越准 */
static float s_place_gain_x;   /* 实测的“像素 -> 毫米”（x 轴） */
static float s_place_gain_ang; /* 实测的“图像角度 -> 车转角度” */
// static float s_place_servo2_deg = PLACE_SERVO2_FIRST_DEG; /* 2号舵机原放置逻辑已停用 */
static s32 s_place_last_step;  /* 上一次平移走了多少毫米 */
static float s_place_last_turn;/* 上一次转了多少度 */
static s16 s_place_still_x[3]; /* 判断画面停稳用的上一帧坐标 */
static s16 s_place_still_y[3];
static u8  s_place_still_init; /* 1 = 停稳判断已经起步 */
static u32 s_place_still_tick; /* 画面最近一次动过的时刻 */
static u32 s_place_dbg_tick;   /* 调试行节流 */
static u8  s_place_phase;      /* 0 = 三圆对位，1 = 执行放置动作 */
static u8  s_place_act_idx;    /* 放置动作表当前下标 */
static u8  s_place_act_busy;   /* 1 = 上一条放置动作还没完成 */
static u8  s_place_act_axis;   /* 1/2 = 步进轴，0 = 舵机 */
static u8  s_place_step_mask;  /* 放置中正在动的步进轴位图：bit0=轴1 bit1=轴2 */
static u8  s_place_step_was_busy; /* 1 = 本轮步进已经检测到在动 */
static u32 s_place_step_stop_tick; /* 两轴都停下的时刻（停稳等待用） */
static u8  s_place_seq_idx;    /* 0..2 = 放置，3..5 = 回收 */
u8  s_place_round;      /* 0 = 第一轮放置，1 = 第二轮放置 */
u8  s_place_skip_recover; /* 1 = 只放不收（暂存区） */
static float s_place_yaw;          /* 对位完成时的车头角度 */
u8  s_place_yaw_ok;         /* 1 = 角度已经记录 */
static u8  s_place_tb_started;     /* 1 = 回正动作已经启动 */
u8  s_place_turning_back;   /* 1 = 机械臂做完，正在把车头转回去 */
static u32 s_place_act_tick;   /* 舵机动作开始时刻 */
static u32 s_place_servo_gap_ms = PLACE_SERVO_GAP_MS;  /* 本次舵机动作等多久 */
static u8  s_place_big_servo1 = 0U;  /* 1 = 正在执行大行程1号舵机动作表（获取第1个物料 / 放回车上第1个槽位） */
static u8  s_place_axis1_rising = 0U;  /* 1 = 1号步进当前正在上升（上升时不允许2号步进同时转） */
static s32 s_align_prev_err;    /* 上一次修正前的误差 */
static u8  s_align_have_prev;   /* 1 = 有上一次误差记录 */
static u8  s_align_started;    /* 0 = 刚进对位，要先给摄像头发 ALL */
static u32 s_align_tick;       /* 发完 ALL 的等待计时 */
static u32 s_align_all_tick;   /* ALL 重发计时，防丢 */
static u32 s_arm_settle_tick;  /* 舵机动作完的稳定计时 */
static float s_align_yaw;      /* 对位开始时记下的车头方向：整个过程不转向 */
static u8    s_align_yaw_fixes;   /* 对位期间原地回正次数 */
s32 s_grab_align_fwd_mm = 0;    /* 原料区对位期间沿车头向前的净位移(mm，向前为正)：抓完判断是否跳过前移 */
static float s_grab_yaw;          /* 抓取前记下的车头角度 */
static u8    s_grab_yaw_ok;       /* 1 = 记下的角度有效 */
static u8    s_grab_return_enable = GRAB_RETURN_ENABLE;  /* 回正开关（变量形式，避免编译器的不可达警告） */
static u8    s_turn_back_started; /* 1 = 已经发了转回原角度的动作 */
static u8    s_switch_armed;      /* 1 = 已收到 T，正在等下一个物块进画面 */
static u32   s_switch_cmd_tick;  /* 001_OK/002_OK 重发计时，防丢 */
static u32   s_switch_frames;     /* 收到 T 时已经收到的坐标行数 */

/*============================ 驻车/锁轮 ============================*/
/* 底盘换成闭环步进以后，电机零速时自己闭环锁住位置，
   原来那套编码器位置伺服（Hold_Capture/Hold_Task）整套删掉。
   这里保留两个空函数，Grab_Task / Place_Task 里的调用不用动。 */
static void Hold_Release(void)
{
}

static void Hold_Service(void)
{
}

void Grab_Reset(void)
{
    Hold_Release();

    s_grab_state  = GRAB_IDLE;
    s_grab_openloop = 0U;
    s_grab_seg    = 0U;
    s_grab_idx    = 0U;
    s_grab_end    = 0U;
    s_grab_busy   = 0U;
    s_grab_axis   = 0U;
    s_still_init  = 0U;
    s_still_frame = MaixCAM_FrameCount();
    s_still_confirmed = 0U;
    s_align_moves = 0U;
    s_align_started = 0U;
    s_align_tick    = 0U;
    s_align_all_tick = 0U;
    s_grab_count      = 0U;
    s_grab_order[0]   = '\0';
    s_align_gain      = 100U;
    s_align_have_last = 0U;
    s_align_last_err  = 0;
    s_align_last_tick = 0U;
    s_align_last_x    = 0;
    s_align_last_y    = 0;
    s_grab_ref_ok     = 0U;
    s_grab_dbg_state  = 0U;
    s_soft_active     = 0U;
    s_soft_tick       = 0U;
    s_ref_in_active   = 0U;
    s_ref_in_tick     = 0U;
    s_ref_in_frames   = 0U;
    s_align_have_prev = 0U;
    s_grab_align_fwd_mm = 0;
    s_arm_settle_tick = 0U;
    s_grab_yaw        = 0.0f;
    s_grab_yaw_ok     = 0U;
    s_switch_armed      = 0U;
    s_switch_frames     = 0U;
    s_switch_cmd_tick   = 0U;
    s_turn_back_started = 0U;
    s_grab_srv_active = 0U;
    s_grab_srv_id     = 0U;
    s_grab_srv_from   = 0.0f;
    s_grab_srv_to     = 0.0f;
    s_grab_srv_tick   = 0U;
    s_grab_srv_dur_ms = 0U;
    s_grab_srv_wait_gap = 0U;
    Tick_Set1msHook(Grab_ServoStep1ms);
}

/* 物料是否已经停稳：坐标连续 GRAB_STILL_MS 没有明显变化 */
static u8 Grab_StillEx(s16 x, s16 y, u16 slow_ms, s16 px_x, s16 px_y)
{
    u32 frames = MaixCAM_FrameCount();

    /* 没有新的一帧就不算“没动”：摄像头空闲时 5Hz 发坐标，
       拿旧坐标计时会把正在转的转盘误判成停稳。 */
    if (frames == s_still_frame)
    {
        return 0U;
    }
    s_still_frame = frames;

    if (s_still_init == 0U)
    {
        s_still_x    = x;
        s_still_y    = y;
        s_still_tick = Tick_Get();
        s_still_init = 1U;
        return 0U;
    }

    if ((Demo_Abs((s32)x - (s32)s_still_x) > px_x) ||
        (Demo_Abs((s32)y - (s32)s_still_y) > px_y))
    {
        s_still_x    = x;
        s_still_y    = y;
        s_still_tick = Tick_Get();
        s_still_confirmed = 0U;   /* 动了：重新按完整 300ms 确认 */
        return 0U;
    }

    if (Tick_Elapsed(s_still_tick) >=
        ((s_still_confirmed != 0U) ? GRAB_STILL_FAST_MS : slow_ms))
    {
        s_still_confirmed = 1U;
        return 1U;
    }

    return 0U;
}

/* 抓取前的最后确认：100ms（约两帧）目标没动，且位置在窗口内就直接抓 */
static u8 Grab_Still(s16 x, s16 y)
{
    /* 抓取前的确认只要求 100ms（约两帧）没动，只要目标进了窗口就直接抓，
       转盘在转的时候一帧就跳出窗口，不会误抓。 */
    return Grab_StillEx(x, y, GRAB_STILL_FAST_MS, GRAB_GRAB_STILL_PX, GRAB_GRAB_STILL_PX);
}

/* 对齐过程用：坐标一帧跳超过 GRAB_STILL_PX 就当物料还在动 */
static u8 Grab_StillMs(s16 x, s16 y, u16 slow_ms)
{
    return Grab_StillEx(x, y, slow_ms, GRAB_STILL_PX, GRAB_STILL_PX);
}

/* 切换识别目标/重新等目标回到对位点时，清掉停稳和窗口计时状态。
   不清理的话上一件物料留下的 s_still_tick 会让新目标刚进窗口的第一帧
   就被误判成“已经停稳”，转盘还在转就提前触发抓取。 */
static void Grab_ClearArriveState(void)
{
    u32 f = MaixCAM_FrameCount();

    s_still_init      = 0U;
    s_still_confirmed = 0U;
    s_still_frame     = f;
    s_soft_active     = 0U;
    s_soft_tick       = 0U;
    s_ref_in_active   = 0U;
    s_ref_in_tick     = 0U;
    s_ref_in_frames   = f;
    s_grab_dbg_state  = 0U;
}

/* 记录对位完成时物块所在的位置：之后抓取就等物块回到这个点附近 */
static void Grab_RefSet(s16 x, s16 y)
{
    s_grab_ref_x  = x;
    s_grab_ref_y  = y;
    s_grab_ref_ok = 1U;
}

/* 对位一步：返回 1 = 已经在死区内（或修正次数到上限） */
static u8 Grab_AlignTask(void)
{
    s16 x;
    s16 y;
    s32 ex;
    s32 ey;
    s32 step;
    s32 err;
    s16 spd;

    if (CarPID_GetState() == CARPID_RUNNING)
    {
        return 0U;                  /* 上一次修正还没走完 */
    }

    if (MaixCAM_HasTarget() == 0U)
    {
        /* 看不到物料就不能算停稳：转盘可能正在转，重新计时 */
        s_still_init = 0U;

        /* 离太近时物块可能出画面 / 检不出来：
           见过物块的话，最后一次已经在死区附近就算对准；
           丢太久就放弃对位直接抓，不能一直卡在这里 */
#if GRAB_LOST_GRAB_ENABLE
        if (s_align_have_last != 0U)
        {
            if (s_align_last_err <= GRAB_ALIGN_LOST_TOL)
            {
                Grab_RefSet(s_align_last_x, s_align_last_y);
                return 1U;
            }
            if (Tick_Elapsed(s_align_last_tick) >= GRAB_ALIGN_LOST_MS)
            {
                Grab_RefSet(s_align_last_x, s_align_last_y);
                return 1U;
            }
        }
#else
        /* 丢目标不盲抓：继续等摄像头重新看到目标，不拿最后坐标硬抓 */
        (void)s_align_have_last;
        (void)s_align_last_err;
        (void)s_align_last_tick;
        (void)s_align_last_x;
        (void)s_align_last_y;
#endif
        return 0U;                  /* 没看到物料，等 */
    }

    MaixCAM_GetCoord(&x, &y);

    ex = (s32)x - (s32)VISION_TARGET_X;
    ey = (s32)y - (s32)VISION_TARGET_Y;

    err = Demo_Abs(ex);
    if (Demo_Abs(ey) > err)
    {
        err = Demo_Abs(ey);
    }

    /* 已经在死区附近：用抓取那套宽松停稳判据（12px/100ms）。
       识别框本身会抖几个像素，如果还按 4px 的“转盘检测”阈值，
       明明对在中心也会被一直判成“还在动”，永远不抓。 */
    if ((Demo_Abs(ex) <= GRAB_ALIGN_DEADBAND_X) &&
        (Demo_Abs(ey) <= GRAB_ALIGN_DEADBAND_Y))
    {
        if (Grab_Still(x, y) == 0U)
        {
            return 0U;              /* 中心附近等它停稳 */
        }
        s_align_last_x    = x;
        s_align_last_y    = y;
        s_align_have_last = 1U;
        s_align_last_err  = err;
        s_align_last_tick = Tick_Get();

        /* 位置位完成后如果车头偏离了对位开始角度，
           先用小角度原地转回再抓；别让车头歪着歪着把物料走了。 */
        {
            float dyaw = s_align_yaw - CarPID_GetYaw();

            while (dyaw > 180.0f)  { dyaw -= 360.0f; }
            while (dyaw < -180.0f) { dyaw += 360.0f; }

            if ((dyaw > GRAB_ALIGN_YAW_REANCHOR_DEG) ||
                (dyaw < -GRAB_ALIGN_YAW_REANCHOR_DEG))
            {
                s_align_yaw = CarPID_GetYaw();
            }
            else if (((dyaw > GRAB_ALIGN_YAW_TOL_DEG) ||
                      (dyaw < -GRAB_ALIGN_YAW_TOL_DEG)) &&
                     (s_align_yaw_fixes < GRAB_ALIGN_YAW_MAX_FIXES))
            {
                if (dyaw > GRAB_ALIGN_YAW_MAX_DEG)  { dyaw = GRAB_ALIGN_YAW_MAX_DEG; }
                if (dyaw < -GRAB_ALIGN_YAW_MAX_DEG) { dyaw = -GRAB_ALIGN_YAW_MAX_DEG; }

                if (CarPID_TurnAngleFine(dyaw, (s16)GRAB_ALIGN_YAW_SPEED) != 0U)
                {
                    s_align_yaw_fixes++;
                    s_still_init = 0U;
                    return 0U;
                }
            }
        }

        Grab_RefSet(x, y);          /* 对准点就是之后的抓取触发点 */
        return 1U;                  /* 对准了 */
    }

    /* 离中心还远：先确认转盘停住再动车。阈值 7px，
       转盘重新转起来一帧跳 8~10 像素仍然能挡住。 */
    if (Grab_StillMs(x, y, (s_align_moves == 0U) ? GRAB_ALIGN_START_STILL_MS : 0U) == 0U)
    {
        return 0U;                  /* 物料还在动，等它停 */
    }

    s_align_last_x = x;
    s_align_last_y = y;
    s_align_have_last = 1U;
    s_align_last_err  = err;
    s_align_last_tick = Tick_Get();

    /* 对位阶段不做原地转向：车头角度锁在 s_align_yaw，直行/横移时
       由 CarPID 的航向环保持这个角度，只沿当前角度前后/左右平移。 */

    if (s_align_moves >= GRAB_ALIGN_MAX_MOVES)
    {
        Grab_RefSet(x, y);
        return 1U;                  /* 修正太多次，先干活，防止方向接反一直走 */
    }
    s_align_moves++;

    /* 误差明显变大（步子迈大了 / 过冲）才把增益减半；
       识别框抖动 1px 或误差持平不能减增益，否则几次就掉到 25% 越走越慢。 */
    if ((s_align_have_prev != 0U) && (err > (s_align_prev_err + 1)))
    {
        s_align_gain = (u8)(s_align_gain / 2U);
        if (s_align_gain < 25U)
        {
            s_align_gain = 25U;
        }
    }
    s_align_prev_err  = err;
    s_align_have_prev = 1U;

    /* 步长按像素误差算：误差小就走得少，收敛更准 */
    step = (s32)(((float)err * GRAB_ALIGN_MM_PER_PX * (float)s_align_gain) / 100.0f);
    if (step > GRAB_ALIGN_MAX_STEP_MM)
    {
        step = GRAB_ALIGN_MAX_STEP_MM;
    }
    if (step < GRAB_ALIGN_MIN_STEP_MM)
    {
        step = GRAB_ALIGN_MIN_STEP_MM;
    }

    /* 步子小的时候速度也放慢：满速起步再急刹，车就是一窜一窜的 */
    spd = (s16)(GRAB_ALIGN_SPEED_MIN + step * 2);
    if (spd > GRAB_ALIGN_SPEED)
    {
        spd = (s16)GRAB_ALIGN_SPEED;
    }

    /* 横移（偏上/偏下）比直行更容易冲过头：先把步长按比例缩小，速度跟着降 */
    if (Demo_Abs(ey) >= Demo_Abs(ex))
    {
        step = (step * GRAB_ALIGN_STRAFE_PCT) / 100;
        if (step < GRAB_ALIGN_MIN_STEP_MM)
        {
            step = GRAB_ALIGN_MIN_STEP_MM;
        }
        spd = (s16)(GRAB_ALIGN_SPEED_MIN + step * 2);
        if (spd > GRAB_ALIGN_SPEED)
        {
            spd = (s16)GRAB_ALIGN_SPEED;
        }
    }

    /* CarPID 距离环剩 CAR_PID_STOP_MM(5mm) 就直接判到位；
       小误差时 step 只有 1~4mm 会被直接跳过、车根本不动，所以指令要先
       补上这 5mm，实际走的距离才接近 step。 */
    step += (s32)CAR_PID_STOP_MM;

    if (Demo_Abs(ey) >= Demo_Abs(ex))
    {
        /* 偏上 -> 向右（正），偏下 -> 向左（负） */
        CarPID_SetNextYawTarget(s_align_yaw);   /* 方向不变，只平移 */
        (void)CarPID_StrafeDistance((ey < 0) ? step : -step, spd);
    }
    else
    {
        /* 偏左 -> 后退（负），偏右 -> 前进（正） */
        s32 drive_cmd = (ex < 0) ? -step : step;

        CarPID_SetNextYawTarget(s_align_yaw);   /* 方向不变，只平移 */
        if (CarPID_DriveDistance(drive_cmd, spd) != 0U)
        {
            /* 记录对位期间向前的净距离（含补偿后的实际指令距离），
               抓完后判断是否还要继续前移 */
            s_grab_align_fwd_mm += drive_cmd;
        }
    }

    s_still_init = 0U;              /* 车动了，画面会变，重新判断静止 */
    return 0U;
}

/* 物块是否已经到达对位点附近并且停稳：到了才允许开始抓 */
static u8 Grab_AtRefPoint(void)
{
    s16 x;
    s16 y;
    s32 dx;
    s32 dy;
    u8  in_tight = 1U;
    u8  in_soft  = 1U;
    u8  still_ok;
    u32 frames;

    s_grab_dbg_state = 0U;

    if (MaixCAM_HasTarget() == 0U)
    {
        /* 看不到目标说明物料可能已经转过/离开窗口：停稳和窗口计时立即清掉，
           重新出现后必须重新停够时间，不能沿用之前的旧计时提前抓。 */
        s_still_init      = 0U;
        s_still_confirmed = 0U;
        s_soft_active     = 0U;
        s_ref_in_active   = 0U;
        s_ref_in_frames   = MaixCAM_FrameCount();
        return 0U;
    }
    frames = MaixCAM_FrameCount();

    MaixCAM_GetCoord(&x, &y);

    dx = Demo_Abs((s32)x - (s32)s_grab_ref_x);
    dy = Demo_Abs((s32)y - (s32)s_grab_ref_y);

    if (s_grab_ref_ok != 0U)
    {
        if ((dx > GRAB_ARRIVE_TOL_PX) || (dy > GRAB_ARRIVE_TOL_Y_PX))
        {
            in_tight = 0U;
        }
        if ((dx > GRAB_ARRIVE_TOL_SOFT_PX) || (dy > GRAB_ARRIVE_TOL_SOFT_Y_PX))
        {
            in_soft = 0U;
        }
    }

    if ((in_tight == 0U) && (in_soft == 0U))
    {
        s_grab_dbg_state = 1U;      /* 宽松窗口都进不去：物料还没转到停料点 */
        s_still_init     = 0U;
        s_soft_active    = 0U;
        s_ref_in_active  = 0U;
        s_ref_in_frames  = frames;
        return 0U;
    }

#if GRAB_AT_REF_STILL
    still_ok = Grab_Still(x, y);
#else
    still_ok = 1U;
#endif

    /* 紧窗口内必须连续停够 GRAB_REF_DWELL_MS（每个新帧都还在紧窗口内）
       才允许抓。原来 100ms 的 Grab_Still 会提前放行，转盘还在慢速转、
       或刚切换颜色时容易误抓。 */
    if (s_grab_ref_ok != 0U)
    {
        if (frames != s_ref_in_frames)
        {
            s_ref_in_frames = frames;
            if (in_tight != 0U)
            {
                if (s_ref_in_active == 0U)
                {
                    s_ref_in_active = 1U;
                    s_ref_in_tick   = Tick_Get();
                }
                else if (Tick_Elapsed(s_ref_in_tick) >= GRAB_REF_DWELL_MS)
                {
                    s_ref_in_active  = 0U;
                    s_soft_active    = 0U;
                    s_grab_dbg_state = 3U;
                    return 1U;
                }
            }
            else
            {
                s_ref_in_active = 0U;
            }
        }
        if (in_tight != 0U)
        {
            s_grab_dbg_state = 2U;  /* 已在紧窗口里，等连续停够时间 */
            return 0U;
        }
    }

    /* 紧窗口外但还在宽松窗口、物料也停住了：等 GRAB_SOFT_GRAB_MS 还进不去
       就按宽松窗口抓，避免第 2、3 个物料在窗口边上抖来抖去一直不抓 */
    if ((in_soft != 0U) && (still_ok != 0U))
    {
        if (s_soft_active == 0U)
        {
            s_soft_active = 1U;
            s_soft_tick   = Tick_Get();
        }
        else if (Tick_Elapsed(s_soft_tick) >= GRAB_SOFT_GRAB_MS)
        {
            s_soft_active    = 0U;
            s_grab_dbg_state = 3U;
            return 1U;
        }
    }
    else
    {
        s_soft_active = 0U;
    }

    s_grab_dbg_state = (in_tight != 0U) ? 2U : 1U;
    return 0U;
}



/* 原料区舵机缓动：由 TIM7 每 1ms 调用一次，按 smoothstep 曲线平滑改角度，
   这样不会受主循环 OLED / 串口刷新影响，也不会一卡一卡。 */
static void Grab_ServoStep1ms(void)
{
    u32 elapsed;
    float u;
    float p;
    float ang;

    if (s_grab_srv_active == 0U)
    {
        return;
    }

    elapsed = Tick_Elapsed(s_grab_srv_tick);
    if (elapsed >= s_grab_srv_dur_ms)
    {
        Servo_SetAngle((ServoId_t)s_grab_srv_id, s_grab_srv_to);
        s_grab_srv_active = 0U;
        return;
    }

    u = (float)elapsed / (float)s_grab_srv_dur_ms;
    p = u * u * (3.0f - 2.0f * u);
    ang = s_grab_srv_from + (s_grab_srv_to - s_grab_srv_from) * p;
    Servo_SetAngle((ServoId_t)s_grab_srv_id, ang);
}

/* 执行一条动作：步进要等转完，舵机要等 VISION_SERVO_GAP_MS */
static void Grab_DoAction(const SeqParams_t *p, const SeqAction_t *a)
{
    u8    kind;
    float prev3;

    prev3 = Servo_GetAngle(SERVO_3);   /* 动作前的角度，用来按转角给等待时间 */
    kind  = a->kind;

    if ((kind == ACT_SERVO1) || (kind == ACT_SERVO3))
    {
        u8    id;
        float target;
        float from;
        float d;

        target = a->value;
        if (kind == ACT_SERVO1)
        {
            id = (u8)SERVO_1;
        }
        else
        {
            id = (u8)SERVO_3;
            if (target < GRAB_SERVO3_CLOSE_DEG)
            {
                target = GRAB_SERVO3_CLOSE_DEG;
            }
        }

        from = Servo_GetAngle((ServoId_t)id);
        d = target - from;
        if (d < 0.0f) { d = -d; }

        s_grab_srv_id   = id;
        s_grab_srv_from = from;
        s_grab_srv_to   = target;
        if ((d < 0.5f) || (GRAB_SERVO_SLEW_DPS <= 0.0f))
        {
            Servo_SetAngle((ServoId_t)id, target);
            s_grab_srv_active = 0U;
        }
        else
        {
            s_grab_srv_dur_ms = (u32)(d * 1000.0f / GRAB_SERVO_SLEW_DPS);
            if (s_grab_srv_dur_ms < 50U)
            {
                s_grab_srv_dur_ms = 50U;
            }
            s_grab_srv_tick   = Tick_Get();
            s_grab_srv_active = 1U;
            s_grab_srv_wait_gap = 1U;
            Servo_SetAngle((ServoId_t)id, from);
        }
    }
    else
    {
        KeySeq_DoAction(p, a);
    }

    s_grab_tick = Tick_Get();
    s_grab_busy = 1U;

    if (kind == ACT_STEPPER1)
    {
        s_grab_axis = 1U;
    }
    else if (kind == ACT_STEPPER2)
    {
        s_grab_axis = 2U;
    }
    else
    {
        s_grab_axis = 0U;           /* 舵机：等它转到位 */
        if (kind == ACT_SERVO3)
        {
            float d = a->value - prev3;

            if (d < 0.0f) { d = -d; }

            /* 按实际转角给等待：50 度以内 250ms，再多每度加 2ms。
               第一次抓取要从 100 度夹到 15 度，固定 250ms 时手还没夹住步进就抬了 */
            s_grab_servo_gap_ms = VISION_SERVO_GAP_FAST_MS;
            if (d > 50.0f)
            {
                s_grab_servo_gap_ms += (u32)((d - 50.0f) * 2.0f);
            }
        }
        else
        {
            s_grab_servo_gap_ms = VISION_SERVO_GAP_MS;
        }
    }
}

/* 上一条动作是否还在进行 */
static u8 Grab_WaitBusy(void)
{
    if (s_grab_axis == 1U)
    {
        if (Stepper_IsBusy(STEPPER_AXIS_1) != 0U)
        {
            return 1U;
        }
        /* 1号轴上下来回停稳后再做下一动作，避免余振传到车架 */
        return (Tick_Elapsed(s_grab_tick) < GRAB_STEPPER_SETTLE_MS) ? 1U : 0U;
    }
    if (s_grab_axis == 2U)
    {
        return (Stepper_IsBusy(STEPPER_AXIS_2) != 0U) ? 1U : 0U;
    }

    if (s_grab_srv_active != 0U)
    {
        return 1U;                  /* 舵机还在缓动 */
    }
    if (s_grab_srv_wait_gap != 0U)
    {
        s_grab_srv_wait_gap = 0U;
        s_grab_tick = Tick_Get();   /* 缓动刚结束，从这一刻开始算停稳等待 */
    }
    return (Tick_Elapsed(s_grab_tick) < s_grab_servo_gap_ms) ? 1U : 0U;
}

/* 把二维码里的一组顺序发给摄像头：SETxxx\n */
static void Grab_SendOrder(const char *order)
{
    char buf[8];
    u8   i = 0U;

    if ((order == 0) || (order[0] == '\0'))
    {
        return;                     /* 没扫到码就用摄像头自己的默认值 */
    }

    buf[0] = 'S';
    buf[1] = 'E';
    buf[2] = 'T';
    while ((order[i] != '\0') && (i < 3U))
    {
        buf[3U + i] = order[i];
        i++;
    }
    buf[3U + i] = '\n';
    buf[4U + i] = '\0';

    MaixCAM_SendString(buf);
}

/* 抓取完把车头转回抓取前的角度：返回 1 = 已经回到位 */
static u8 Grab_TurnBack(void)
{
    float delta;

    if (s_grab_return_enable == 0U)
    {
        return 1U;                  /* 回正已关闭，见 GRAB_RETURN_ENABLE 说明 */
    }

    if (s_grab_yaw_ok == 0U)
    {
        return 1U;                  /* 抓取前没记到角度，直接往下走 */
    }

    if (s_turn_back_started == 0U)
    {
        delta = s_grab_yaw - CarPID_GetYaw();
        while (delta > 180.0f)
        {
            delta -= 360.0f;
        }
        while (delta < -180.0f)
        {
            delta += 360.0f;
        }

        if ((delta <= GRAB_RETURN_TOL_DEG) && (delta >= -GRAB_RETURN_TOL_DEG))
        {
            return 1U;              /* 没偏，不用转 */
        }

        if ((delta > GRAB_RETURN_MAX_DEG) || (delta < -GRAB_RETURN_MAX_DEG))
        {
            return 1U;              /* 偏太多，多半是 IMU 漂了，不是车真被转歪 */
        }

        if (CarPID_TurnAngleFine(delta, GRAB_RETURN_SPEED) == 0U)
        {
            return 1U;              /* IMU 没准备好，转不了，别卡死 */
        }

        s_turn_back_started = 1U;
        return 0U;
    }

    if (CarPID_GetState() == CARPID_RUNNING)
    {
        return 0U;
    }

    s_turn_back_started = 0U;
    return 1U;                      /* 转完（或超时/中止），继续走 */
}

/* 返回 1 = 整个抓取流程完成 */
u8 Grab_Task(const SeqParams_t *p, const SeqAction_t *a, u8 count)
{

    /* 锁轮只在机械臂动作期间开：视觉对位、抓完回正都是 CarPID 在主动挪车，
       这段时间放开，免得和纠正逻辑打架（车会被顶得来回走）。 */
    if ((s_grab_state == GRAB_ALIGN) || (s_grab_state == GRAB_TURN_BACK) ||
        (s_grab_state == GRAB_IDLE) || (s_grab_state == GRAB_DONE))
    {
        Hold_Release();
    }
    else
    {
        Hold_Service();    /* 机械臂在动：CarPID 没在跑就锁轮 */
    }
    switch (s_grab_state)
    {
        case GRAB_IDLE:
            if (count < 36U)
            {
                s_grab_state = GRAB_DONE;
                break;
            }

            /* 抓取前先记住当前车头角度，抓完再转回来 */
            s_grab_yaw    = CarPID_GetYaw();
            s_grab_yaw_ok = 1U;

            /* 第一次抓取用第 1 组，第二次抓取用第 3 组 */
            {
                const char *ord;
                u8 k;
                ord = (s_grab_count == 0U) ? s_qr_g[0] : s_qr_g[2];
                for (k = 0U; (k < 3U) && (ord[k] != '\0'); k++)
                {
                    s_grab_order[k] = ord[k];
                }
                s_grab_order[k] = '\0';
                Grab_SendOrder(s_grab_order);
                delay_ms(60);   /* 给摄像头一帧时间处理 SET，再发后面的 OK */
            }
            /* 放置顺序跟批次走：同一批的粗加工区和暂存区用同一组顺序
               （第 1 批 = 第 2 组，第 2 批 = 第 4 组），下一批抓料时才切换 */
            s_place_round = (s_grab_count == 0U) ? 0U : 1U;

            s_grab_count++;

            s_grab_seg    = 0U;
            s_grab_busy   = 0U;
            s_still_init  = 0U;
            s_still_frame = MaixCAM_FrameCount();
            s_still_confirmed = 0U;
            s_align_moves = 0U;
            /* 第二次到原料区：机械臂在上次暂存区放置完已经摆成抓取前姿态，
               跳过第 1~4 条初始化动作，直接进入视觉对位 */
            s_grab_state  = (s_grab_count >= 2U) ? GRAB_SETUP_STEP2B : GRAB_SETUP_STEP;
            break;

        case GRAB_SETUP_STEP:
            if (s_grab_busy == 0U)
            {
                Grab_DoAction(p, &a[0]);        /* 步进 1 回原点 */
            }
            else if (Grab_WaitBusy() == 0U)
            {
                s_grab_busy  = 0U;
                s_grab_state = GRAB_SETUP_STEP2;
            }
            break;

        case GRAB_SETUP_STEP2:
            if (s_grab_busy == 0U)
            {
                Grab_DoAction(p, &a[1]);        /* 步进 2 正转 1.0 圈（先于舵机） */
            }
            else if (Grab_WaitBusy() == 0U)
            {
                s_grab_busy  = 0U;
                s_grab_state = GRAB_SETUP_SERVO3;
            }
            break;

        case GRAB_SETUP_STEP2B:
            /* 第二次到原料区：机械臂姿态已经就位，只补一步 2 号步进正转 2.0 圈，
               转完直接进入视觉对位 */
            if (s_grab_busy == 0U)
            {
                SeqAction_t act2;

                act2.kind  = ACT_STEPPER2;
                act2.value = +2.0f;
                Grab_DoAction(p, &act2);
            }
            else if (Grab_WaitBusy() == 0U)
            {
                s_grab_busy  = 0U;
                s_grab_state = GRAB_ALIGN;
            }
            break;

        case GRAB_SETUP_SERVO3:
            if (s_grab_busy == 0U)
            {
                Grab_DoAction(p, &a[2]);        /* 3 号舵机到 90° */
            }
            else if (Grab_WaitBusy() == 0U)
            {
                s_grab_busy  = 0U;
                s_grab_state = GRAB_SETUP_SERVO;
            }
            break;

        case GRAB_SETUP_SERVO:
            if (s_grab_busy == 0U)
            {
                Grab_DoAction(p, &a[3]);        /* 舵机 1 到 70° */
            }
            else if (Grab_WaitBusy() == 0U)
            {
                s_grab_busy       = 0U;
                s_grab_idx        = 4U;
                s_grab_end        = 13U;
                s_arm_settle_tick = Tick_Get();
                s_grab_state      = GRAB_ARM_SETTLE;  /* 等机械臂彻底转到位再对位 */
            }
            break;

        case GRAB_ARM_SETTLE:
            if (Tick_Elapsed(s_arm_settle_tick) >= GRAB_ARM_SETTLE_MS)
            {
                if (s_grab_openloop != 0U)
                {
                    /* 测试模式：不做三圆物料对位，直接开始第一段抓取 */
                    s_grab_idx   = 4U;
                    s_grab_end   = 13U;
                    s_grab_state = GRAB_RUN;
                }
                else
                {
                    s_align_started = 0U;
                    s_align_moves   = 0U;
                    s_grab_state    = GRAB_ALIGN;
                }
            }
            break;


        case GRAB_ALIGN:
            if (s_align_started == 0U)
            {
                /* 对位前让摄像头先认全部物料 */
                MaixCAM_SendString("ALL\n");
                s_align_all_tick = Tick_Get();
                s_align_started   = 1U;
                s_align_gain      = 100U;
                s_align_have_last = 0U;
                s_align_yaw       = CarPID_GetYaw();   /* 锁住当前车头方向，对位只平移不原地转 */
                s_align_yaw_fixes = 0U;
                s_grab_align_fwd_mm = 0;
                s_align_last_tick = Tick_Get();
                s_grab_ref_ok     = 0U;
                s_align_have_prev = 0U;
                s_align_tick    = Tick_Get();
                s_still_init    = 0U;
                break;
            }

            if (Tick_Elapsed(s_align_all_tick) >= 2000U)
            {
                MaixCAM_SendString("ALL\n");   /* 防丢：对位期间每 2000ms 重发 */
                s_align_all_tick = Tick_Get();
            }

            if (Tick_Elapsed(s_align_tick) < 100U)
            {
                break;                  /* 给摄像头一点时间切模式 */
            }

            if (Grab_AlignTask() != 0U)
            {
#if GRAB_FIRST_DIRECT
                /* 对位用的就是当前物料：直接抓第一段。
                   2-5 物料抓取就是坐标进窗口立刻执行 3~13，
                   不再等 GO / T / 300ms 停稳。
                   GO 先发，让摄像头退出 ALL；第一段抓完发 001_OK 切下一个目标。 */
                if (s_grab_order[0] != '\0')
                {
                    Grab_SendOrder(s_grab_order);
                    delay_ms(60);
                }
                MaixCAM_ClearTargetSwitched();
                MaixCAM_SendString("GO\n");
                s_align_started = 0U;
                s_align_moves   = 0U;
                s_switch_armed  = 0U;
                s_grab_idx      = 4U;
                s_grab_end      = 13U;
                s_still_init    = 0U;
                s_grab_state    = GRAB_RUN;
#else
                /* 对好位：让摄像头切回按顺序识别，
                   等它确认并看到当前目标物块后再开始抓，
                   否则还没切过去就动手，抓的顺序会不对 */
                if (s_grab_order[0] != '\0')
                {
                    Grab_SendOrder(s_grab_order);
                    delay_ms(60);
                }
                MaixCAM_ClearTargetSwitched();
                MaixCAM_SendString("GO\n");
                s_align_started = 0U;
                s_align_moves   = 0U;
                Grab_ClearArriveState();
                s_grab_state    = GRAB_WAIT_SWITCH;
#endif
            }
            break;

        case GRAB_RUN:
            if (s_grab_busy != 0U)
            {
                if (Grab_WaitBusy() != 0U)
                {
                    break;
                }
                s_grab_busy = 0U;
            }

            if (s_grab_idx > s_grab_end)
            {
                if (s_grab_openloop != 0U)
                {
                    /* 测试模式：不切目标、不等 T、不查对位点，直接接下一段 */
                    if (s_grab_seg == 0U)
                    {
                        s_grab_seg = 1U;
                        s_grab_idx = 14U;
                        s_grab_end = 23U;
                    }
                    else if (s_grab_seg == 1U)
                    {
                        s_grab_seg = 2U;
                        s_grab_idx = 24U;
                        s_grab_end = 35U;
                    }
                    else
                    {
                        s_grab_state = GRAB_DONE;   /* 测试模式不做抓完回转 */
                    }
                    break;
                }

                if (s_grab_seg == 0U)
                {
                    MaixCAM_ClearTargetSwitched();
                    if (s_grab_order[0] != '\0')
                    {
                        Grab_SendOrder(s_grab_order);
                        delay_ms(60);   /* 给摄像头一帧时间处理 SET，再发后面的 OK */
                    }
                    MaixCAM_SendString("001_OK\n");
                    s_switch_cmd_tick = Tick_Get();
                    s_grab_seg   = 1U;
                    Grab_ClearArriveState();
                    s_grab_state = GRAB_WAIT_SWITCH;
                }
                else if (s_grab_seg == 1U)
                {
                    MaixCAM_ClearTargetSwitched();
                    if (s_grab_order[0] != '\0')
                    {
                        Grab_SendOrder(s_grab_order);
                        delay_ms(60);   /* 给摄像头一帧时间处理 SET，再发后面的 OK */
                    }
                    MaixCAM_SendString("002_OK\n");
                    s_switch_cmd_tick = Tick_Get();
                    s_grab_seg   = 2U;
                    Grab_ClearArriveState();
                    s_grab_state = GRAB_WAIT_SWITCH;
                }
                else
                {
                    s_turn_back_started = 0U;
                    s_grab_state = GRAB_TURN_BACK;  /* 抓完先转回原来的角度 */
                }
                break;
            }

            Grab_DoAction(p, &a[s_grab_idx]);
            s_grab_idx++;
            break;

        case GRAB_WAIT_SWITCH:
            if (MaixCAM_TargetSwitched() == 0U)
            {
                if ((s_grab_seg == 1U) || (s_grab_seg == 2U))
                {
                    if (Tick_Elapsed(s_switch_cmd_tick) >= 2000U)
                    {
                        if (s_grab_order[0] != '\0')
                        {
                            Grab_SendOrder(s_grab_order);
                            delay_ms(60);   /* 给摄像头一帧时间处理 SET，再发后面的 OK */
                        }
                        if (s_grab_seg == 1U)
                        {
                            MaixCAM_SendString("001_OK\n");
                        }
                        else
                        {
                            MaixCAM_SendString("002_OK\n");
                        }
                        s_switch_cmd_tick = Tick_Get();
                    }
                }
                break;
            }

            if (s_switch_armed == 0U)
            {
                /* 刚收到 T<数字>：记下当前坐标行数。
                   T 是摄像头切完目标才回的，
                   这之后收到的坐标行一定属于新目标，
                   不会拿上一个物块的旧坐标直接开抓 */
                Grab_ClearArriveState();
                s_switch_armed    = 1U;
                s_switch_frames   = MaixCAM_FrameCount();
                break;
            }

            if (MaixCAM_FrameCount() == s_switch_frames)
            {
                break;                  /* 还没有新目标的坐标行 */
            }

            if (Grab_AtRefPoint() == 0U)
            {
                /* 物块必须真的回到对位点窗口里、并且停稳，才开抓；
                   看不到/没到位就一直等，不盲抓、不超时抓 */
                break;
            }

            s_switch_armed = 0U;
            if (s_grab_seg == 0U)
            {
                s_grab_idx = 4U;
                s_grab_end = 13U;
            }
            else if (s_grab_seg == 1U)
            {
                s_grab_idx = 14U;
                s_grab_end = 23U;
            }
            else
            {
                s_grab_idx = 24U;
                s_grab_end = 35U;
            }

            Grab_ClearArriveState();
            s_align_moves   = 0U;
            s_align_started = 0U;
            s_grab_state    = GRAB_RUN;   /* 只在第一次抓取前对位，后面不再挪车 */
            break;

        case GRAB_TURN_BACK:
            if (Grab_TurnBack() != 0U)
            {
                s_grab_state = GRAB_DONE;
            }
            break;

        case GRAB_DONE:
            /* 下一次到原料区还要重新走一遍，
               不能一直停在 DONE，否则第二次抓取会被直接跳过 */
            s_grab_state = GRAB_IDLE;
            Hold_Release();
            Mecanum_Stop();
            return 1U;

        default:
            break;
    }

    return 0U;
}


/* 没有 OLED 时也把抓取/对位状态发到串口屏 t0：
   G:状态 \r C:摄像头状态 A修正次数 \r 目标坐标。
   每 300ms 最多发一次，避免刷屏堵塞串口发送队列。 */
static u32 s_grab_scr_tick = 0U;
static char s_grab_scr[64];

static void Grab_ShowScreen(const char *gs, const char *cam)
{
    s16 x = 0;
    s16 y = 0;

    if (Tick_Elapsed(s_grab_scr_tick) < 300U)
    {
        return;
    }
    s_grab_scr_tick = Tick_Get();

    if (MaixCAM_HasTarget() != 0U)
    {
        MaixCAM_GetCoord(&x, &y);
        (void)sprintf(s_grab_scr, "G:%s\\rC:%s A%02u\\r%d,%d",
                      gs, cam, (unsigned)s_align_moves, (int)x, (int)y);
    }
    else
    {
        (void)sprintf(s_grab_scr, "G:%s\\rC:%s A%02u",
                      gs, cam, (unsigned)s_align_moves);
    }
    USART1_SendTxt(s_grab_scr);
}

/* 抓取过程调试：NAV 模式下覆盖 OLED 第 4 行，只显示、不影响抓取逻辑。
   G:SET1/SET2/ARM/ALGN/WAIT/RUN/TURN/DONE = 抓取状态；
   C:NO = 摄像头掉线，C:0 = 在线但没目标，C:Y = 有目标；
   Axx = 本轮对位已经修正了几次。 */
void Grab_ShowDebug(void)
{
    const char *gs;
    const char *cam;
    char buf[17];
    u8 n;
    s16 x;
    s16 y;

    switch (s_grab_state)
    {
        case GRAB_SETUP_STEP:  gs = "SET1"; break;
        case GRAB_SETUP_STEP2: gs = "SET2"; break;
        case GRAB_SETUP_STEP2B: gs = "S2B "; break;
        case GRAB_SETUP_SERVO3: gs = "SET3"; break;
        case GRAB_SETUP_SERVO: gs = "SET4"; break;
        case GRAB_ARM_SETTLE:  gs = "ARM "; break;
        case GRAB_ALIGN:       gs = "ALGN"; break;
        case GRAB_WAIT_SWITCH: gs = "WAIT"; break;
        case GRAB_RUN:         gs = "RUN "; break;
        case GRAB_TURN_BACK:   gs = "TURN"; break;
        case GRAB_DONE:        gs = "DONE"; break;
        default:               gs = "IDLE"; break;
    }

    if (MaixCAM_Online() == 0U)
    {
        cam = "NO";
    }
    else if (MaixCAM_HasTarget() == 0U)
    {
        cam = "0 ";
    }
    else if (MaixCAM_TargetSwitched() == 0U)
    {
        cam = "Y ";                 /* 有目标，但还没收到 T<数字> 确认 */
    }
    else
    {
        cam = "YT";                 /* 有目标且已收到 T：说明 GO 已经到摄像头 */
    }

    if ((s_grab_state == GRAB_WAIT_SWITCH) && (MaixCAM_HasTarget() != 0U))
    {
        /* 等待切目标时显示 seg 和“目标坐标 - 对位记录点”的 dx,dy。 */
        MaixCAM_GetCoord(&x, &y);
        n = (u8)sprintf(buf, "W%u%u %d,%d", (unsigned)s_grab_seg,
                        (unsigned)s_grab_dbg_state,
                        (int)((s32)x - (s32)s_grab_ref_x),
                        (int)((s32)y - (s32)s_grab_ref_y));
    }
    else
    {
        n = (u8)sprintf(buf, "G:%-4s C:%s A%02u", gs, cam,
                        (unsigned)s_align_moves);
    }
    while (n < 16U)
    {
        buf[n] = ' ';
        n++;
    }
    buf[16] = '\0';

    OLED_IIC_ShowString(4, 1, buf);
    Grab_ShowScreen(gs, cam);
}


/*============================ 粗加工区放置对位 ============================*/
/* 在粗加工区停车后调用：摄像头发三个圆的【框中心】，三点连成一条水平线。
   1) 这条线偏离水平的角度 -> 转车
   2) 中间圆环 y 误差 -> 左右横移（CarPID_StrafeDistance）
   3) 中间圆环 x 误差 -> 前后移动（CarPID_DriveDistance）
   对位完成后按 s_place_order[] 依次执行放置表和回收表。
   返回 1 = 放置+回收完成，或超时/动作次数上限结束 */
void Place_Reset(void)
{
    Hold_Release();

    s_place_started    = 0U;
    s_place_big_servo1 = 0U;
    s_place_axis1_rising = 0U;
    s_place_moves      = 0U;
    s_place_have_prev  = 0U;
    s_place_turn_dir   = (s16)PLACE_TURN_DIR_INIT;
    s_place_start_tick = 0U;
    s_place_frames     = 0U;
    s_place_last_circle_tick = 0U;
    s_place_have_y     = 0U;
    s_place_have_x     = 0U;
    s_place_y_dir      = (s16)PLACE_Y_DIR_INIT;
    s_place_x_dir      = 1;
    s_place_last_axis  = 0U;
    s_place_prev_y     = 0;
    s_place_prev_x     = 0;
    s_place_prev_ang   = 0.0f;
    s_place_gain_y     = PLACE_MM_PER_PX;
    s_place_gain_x     = PLACE_MM_PER_PX_X;
    s_place_gain_ang   = PLACE_TURN_GAIN;
    // s_place_servo2_deg = PLACE_SERVO2_START_DEG;   /* 2号舵机原放置逻辑已停用 */
    s_place_last_step  = 0;
    s_place_last_turn  = 0.0f;
    s_place_still_init = 0U;
    s_place_still_tick = 0U;
    s_place_phase      = 0U;
    s_place_act_idx    = 0U;
    s_place_act_busy   = 0U;
    s_place_seq_idx = 0U;
    s_place_act_axis   = 0U;
    s_place_step_mask  = 0U;
    s_place_step_was_busy = 0U;
    s_place_step_stop_tick = 0U;
    s_place_act_tick   = 0U;
    s_place_tb_started   = 0U;
    s_place_turning_back = 0U;
}

/* 画面停稳判断：三个圆的坐标连续 PLACE_STILL_MS 变化都不超过 PLACE_STILL_PX 才算稳。
   车走完还会晃一下，晃的时候读到的误差是假的，按假的误差再走只会越纠越乱。 */
static u8 Place_Still(s16 *cx, s16 *cy)
{
    u8  i;
    s16 d;
    s16 m;

    if (s_place_still_init == 0U)
    {
        for (i = 0U; i < 3U; i++)
        {
            s_place_still_x[i] = cx[i];
            s_place_still_y[i] = cy[i];
        }
        s_place_still_init = 1U;
        s_place_still_tick = Tick_Get();
        return 0U;
    }

    m = 0;
    for (i = 0U; i < 3U; i++)
    {
        if ((cx[i] == 30000) || (cy[i] == 30000) ||
            (s_place_still_x[i] == 30000) || (s_place_still_y[i] == 30000))
        {
            s_place_still_x[i] = cx[i];
            s_place_still_y[i] = cy[i];
            continue;               /* 这一点这帧没有，不参与比较 */
        }

        d = (s16)(cx[i] - s_place_still_x[i]);
        if (d < 0) { d = (s16)(-d); }
        if (d > m) { m = d; }

        d = (s16)(cy[i] - s_place_still_y[i]);
        if (d < 0) { d = (s16)(-d); }
        if (d > m) { m = d; }
    }

    if (m > PLACE_STILL_PX)
    {
        for (i = 0U; i < 3U; i++)
        {
            s_place_still_x[i] = cx[i];
            s_place_still_y[i] = cy[i];
        }
        s_place_still_tick = Tick_Get();
        return 0U;
    }

    return (Tick_Elapsed(s_place_still_tick) >= PLACE_STILL_MS) ? 1U : 0U;
}

/* 放置对位调试：把当前角度/两个方向的误差发到摄像头屏幕上（RX 那行）显示，
   现场能直接看到车在纠什么。不发也不影响动作，只是看得见更方便 */
static void Place_SendDebug(float ang, s32 yerr, s32 xerr, u8 mv)
{
    char buf[32];
    s32  a10;

    a10 = (s32)(ang * 10.0f + ((ang >= 0.0f) ? 0.5f : -0.5f));
    (void)sprintf(buf, "D%d,%d,%d,%u\n",
                  (int)a10, (int)yerr, (int)xerr, (unsigned)mv);
    MaixCAM_SendString(buf);
}

/* ===== 抓取动作表：Grab_Task 分段执行，后面继续加行就行 =====
   格式：{ 动作类型, 数值 }；舵机填角度，步进填圈数（负值=反转）。
   2 号舵机已拆掉：原第 15、26 条（2 号舵机 +90°）已注释掉。
   第 1~4 条在抓取前执行；第 5~14、16~25、27~38 条分三段执行
   （对应数组下标 4~13、14~23、24~35）。 */
SeqAction_t actions[] =
{
    { ACT_STEPPER1, +1.6f },   /* 第 1 条：步进电机 1 正转 1.6 圈（初始化，只跑一次） */
    { ACT_STEPPER2, +0.8f },   /* 第 2 条：步进电机 2 正转 0.4 圈（抓取前，先于 1 号舵机） */
    { ACT_SERVO3,   100.0f },   /* 第 3 条：3 号舵机 -> 100°（抓取前，先于 1 号舵机） */
    { ACT_SERVO1,   69.0f },   /* 第 4 条：1 号舵机 -> 69° */
    { ACT_STEPPER1, -1.0f },   /* 第 5 条：步进电机 1 反转 1.0 圈（视觉到位后自动跑 5～15） */
    { ACT_SERVO3,   0.0f },    /* 第 6 条：3 号舵机 -> 0°（跟随第 5 条自动执行） */
    { ACT_STEPPER1, +1.0f },   /* 第 7 条：电机 1 回升到下降前（抵消第 5 条） */
    { ACT_SERVO1,   298.0f },  /* 第 8 条：1 号舵机 -> 298° */
    { ACT_STEPPER2, -2.0f },   /* 第 9 条：步进电机 2 反转 2.0 圈 */
    { ACT_STEPPER1, -0.8f },   /* 第 10 条：步进电机 1 反转 0.8 圈 */
    { ACT_SERVO3,   55.0f },   /* 第 11 条：3 号舵机 -> 55° */
    { ACT_STEPPER1, +0.8f },   /* 第 12 条：电机 1 回升到第 10 条下降前 */
    { ACT_STEPPER2, +2.0f },   /* 第 13 条：电机 2 回到原来的角度（抵消第 9 条的 -2.0） */
    { ACT_SERVO1,   69.0f },   /* 第 14 条：1 号舵机 -> 69° */
//    { ACT_SERVO2_REL, +90.0f },/* 第 15 条：2 号舵机 +90°（跑完发 001_OK，等第 2 个目标） */
    { ACT_STEPPER1, -1.0f },   /* 第 16 条：步进电机 1 反转 1.0 圈 */
    { ACT_SERVO3,   0.0f },    /* 第 17 条：3 号舵机 -> 0° */
    { ACT_STEPPER1, +1.0f },   /* 第 18 条：电机 1 回升 +1.0 圈（抵消第 16 条） */
    { ACT_SERVO1,   265.0f },  /* 第 19 条：1 号舵机 -> 265° */
    { ACT_STEPPER2, -1.8f },   /* 第 20 条：步进电机 2 反转 1.8 圈 */
    { ACT_STEPPER1, -0.8f },   /* 第 21 条：步进电机 1 反转 0.8 圈 */
    { ACT_SERVO3,   55.0f },   /* 第 22 条：3 号舵机 -> 55° */
    { ACT_STEPPER1, +0.8f },   /* 第 23 条：电机 1 回升到第 21 条下降前 */
    { ACT_STEPPER2, +1.8f },   /* 第 24 条：电机 2 回到原来的角度 */
    { ACT_SERVO1,   69.0f },   /* 第 25 条：1 号舵机 -> 69° */
//    { ACT_SERVO2_REL, +90.0f },/* 第 26 条：2 号舵机 +90°（跑完发 002_OK，等第 3 个目标） */
    { ACT_STEPPER1, -1.0f },   /* 第 27 条：步进电机 1 反转 1.0 圈（第 3 个目标到位后） */
    { ACT_SERVO3,   0.0f },    /* 第 28 条：3 号舵机 -> 0°（之后重复第 7～14 条） */
    { ACT_STEPPER1, +1.0f },   /* 第 29 条：电机 1 回升（同第 7 条） */
    { ACT_SERVO1,   234.0f },  /* 第 30 条：1 号舵机 -> 234°（同第 8 条） */
    { ACT_STEPPER2, -1.2f },   /* 第 31 条：步进电机 2 反转 1.2 圈 */
    { ACT_STEPPER1, -0.8f },   /* 第 32 条：步进电机 1 反转 0.8 圈（同第 10 条） */
    { ACT_SERVO3,   55.0f },   /* 第 33 条：3 号舵机 -> 55°（同第 11 条） */
    { ACT_STEPPER1, +0.8f },   /* 第 34 条：电机 1 回升（同第 12 条） */
    { ACT_STEPPER2, +1.2f },   /* 第 35 条：电机 2 回到原来的角度 */
    { ACT_SERVO1,   69.0f },   /* 第 36 条：1 号舵机 -> 69°（同第 14 条，最后一条） */
    { ACT_STEPPER2, -2.0f },   /* 第 37 条：步进电机 2 反转 2.0 圈（抓完收回） */
    { ACT_SERVO3,   70.0f },   /* 第 38 条：3 号舵机 -> 70°（搬运姿态） */
    /* 下面继续加，例如：
       { ACT_SERVO2,   45.0f },
       { ACT_STEPPER2, -1.6f }, */
};
const u8 g_action_count = (u8)(sizeof(actions) / sizeof(actions[0]));


/* 圆环对位完成后，先把 3 号舵机摆到 40° 再开始获取物料 */
static const SeqAction_t s_place_prep_actions[] =
{
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40° */
};
#define PLACE_PREP_ACTION_COUNT  ((u8)(sizeof(s_place_prep_actions) / sizeof(s_place_prep_actions[0])))
/* ===== 放置前获取物料动作（2 号舵机已拆，只剩舵机1/3） =====
   抓取动作表结束时：1 号舵机在 68°；步进2 最后已转过 -2.0 圈，
   正对第 1 个物料存放位（对应抓取时 1 号转 298° 放下的位置），
   所以第 1 个物料不用再动步进2。
   第 2/3 个物料按抓取时存放位置去取：1 号分别 265°/235°；
   步进2 去取完后再转回原来的角度（原位置），再去放置。 */
static const SeqAction_t s_place_get1_actions[] =
{
    { ACT_SERVO1,   298.0f },               /* 1号舵机 68° -> 298° */
    { ACT_STEPPER1, -0.5f },                /* 步进1 下降 -0.5 圈 */
    { ACT_SERVO3,   0.0f },                 /* 3号舵机夹紧 -> 0°（下限夹到 15°） */
    { ACT_STEPPER1, 1.5f },                 /* 步进1 升回 +1.5 圈 */
};
#define PLACE_GET1_ACTION_COUNT  ((u8)(sizeof(s_place_get1_actions) / sizeof(s_place_get1_actions[0])))

static const SeqAction_t s_place_get2_actions[] =
{
    { ACT_SERVO1,   265.0f },               /* 取第 2 个物料 */
    { ACT_STEPPER2, 0.2f },                 /* 步进2 移到第2个物料位置 */
    { ACT_STEPPER1, -0.5f },
    { ACT_SERVO3,   0.0f },
    { ACT_STEPPER1, 1.5f },
    { ACT_STEPPER2, -0.2f },                /* 步进2 转回原来的位置/角度 */
};
#define PLACE_GET2_ACTION_COUNT  ((u8)(sizeof(s_place_get2_actions) / sizeof(s_place_get2_actions[0])))

static const SeqAction_t s_place_get3_actions[] =
{
    { ACT_SERVO1,   234.0f },               /* 取第 3 个物料 */
    { ACT_STEPPER2, 0.8f },                 /* 步进2 移到第3个物料位置（相对原位置 +0.8） */
    { ACT_STEPPER1, -0.5f },
    { ACT_SERVO3,   0.0f },
    { ACT_STEPPER1, 1.5f },
    { ACT_STEPPER2, -0.8f },                /* 步进2 转回原来的位置/角度 */
};
#define PLACE_GET3_ACTION_COUNT  ((u8)(sizeof(s_place_get3_actions) / sizeof(s_place_get3_actions[0])))

/* 圆环2的放置动作；执行顺序由 s_place_order[] 决定 */
static const SeqAction_t s_place_ring2_actions[] =
{
    { ACT_SERVO1,   72.0f },                /* 1号舵机 -> 72° */
    { ACT_STEPPER1, -4.28f },               /* 步进1 -4.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
};
#define PLACE_RING2_ACTION_COUNT  ((u8)(sizeof(s_place_ring2_actions) / sizeof(s_place_ring2_actions[0])))

/* 圆环1的放置动作（当前顺序：圆环3之后） */
static const SeqAction_t s_place_ring1_actions[] =
{
    { ACT_SERVO1,   118.0f },               /* 1号舵机 -> 118° */
    { ACT_STEPPER2, 1.1f },                 /* 步进2 +1.1 圈 */
    { ACT_STEPPER1, -4.28f },               /* 步进1 -4.28 圈 */
    { ACT_SERVO3,   50.0f },                /* 3号舵机 -> 50°（松开物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.1f },                /* 步进2 -1.1 圈 */
};
#define PLACE_RING1_ACTION_COUNT  ((u8)(sizeof(s_place_ring1_actions) / sizeof(s_place_ring1_actions[0])))

/* 圆环3的放置动作（当前顺序：圆环2之后） */
static const SeqAction_t s_place_ring3_actions[] =
{
    { ACT_SERVO1,   29.0f },                /* 1号舵机 -> 29° */
    { ACT_STEPPER2, 1.9f },                 /* 步进2 +1.9 圈 */
    { ACT_STEPPER1, -4.28f },               /* 步进1 -4.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.9f },                /* 步进2 -1.9 圈 */
};
#define PLACE_RING3_ACTION_COUNT  ((u8)(sizeof(s_place_ring3_actions) / sizeof(s_place_ring3_actions[0])))

/* ===== 第二轮暂存区专用放置表 =====
   和第二轮暂存区以外的第一轮放置表保持完全一致（方便之后再单独改）：
   步进1 用 -4.28 / +3.28 圈，不走第一轮的简化高度。 */
/* 圆环2：第二轮暂存区专用（与第一轮完全一致，可单独改） */
static const SeqAction_t s_place_store2_ring2_actions[] =
{
    { ACT_SERVO1,   72.0f },                /* 1号舵机 -> 72° */
    { ACT_STEPPER1, -2.28f },               /* 步进1 -2.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 1.28f },                /* 步进1 +1.28 圈 */
};
#define PLACE_STORE2_RING2_ACTION_COUNT  ((u8)(sizeof(s_place_store2_ring2_actions) / sizeof(s_place_store2_ring2_actions[0])))

/* 圆环1：第二轮暂存区专用（与第一轮完全一致，可单独改） */
static const SeqAction_t s_place_store2_ring1_actions[] =
{
    { ACT_SERVO1,   118.0f },               /* 1号舵机 -> 118° */
    { ACT_STEPPER2, 1.1f },                 /* 步进2 +1.1 圈 */
    { ACT_STEPPER1, -2.28f },               /* 步进1 -2.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 1.28f },                /* 步进1 +1.28 圈 */
    { ACT_STEPPER2, -1.1f },                /* 步进2 -1.1 圈 */
};
#define PLACE_STORE2_RING1_ACTION_COUNT  ((u8)(sizeof(s_place_store2_ring1_actions) / sizeof(s_place_store2_ring1_actions[0])))

/* 圆环3：第二轮暂存区专用（与第一轮完全一致，可单独改） */
static const SeqAction_t s_place_store2_ring3_actions[] =
{
    { ACT_SERVO1,   29.0f },                /* 1号舵机 -> 29° */
    { ACT_STEPPER2, 1.9f },                 /* 步进2 +1.9 圈 */
    { ACT_STEPPER1, -2.28f },               /* 步进1 -2.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 1.28f },                /* 步进1 +1.28 圈 */
    { ACT_STEPPER2, -1.9f },                /* 步进2 -1.9 圈 */
};
#define PLACE_STORE2_RING3_ACTION_COUNT  ((u8)(sizeof(s_place_store2_ring3_actions) / sizeof(s_place_store2_ring3_actions[0])))


/* 圆环2的回收动作（只从圆环取回物料，放到车上的动作在后面单独执行） */
static const SeqAction_t s_place_recover_ring2_actions[] =
{
    { ACT_SERVO1,   72.0f },                /* 1号舵机 -> 72° */
    { ACT_STEPPER1, -3.28f },               /* 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 3号舵机 -> 0°（夹紧物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
};
#define PLACE_RECOVER_RING2_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring2_actions) / sizeof(s_place_recover_ring2_actions[0])))

/* 圆环1的回收动作（只从圆环取回物料） */
static const SeqAction_t s_place_recover_ring1_actions[] =
{
    { ACT_SERVO1,   119.0f },               /* 1号舵机 -> 119° */
    { ACT_STEPPER2, 1.1f },                 /* 步进2 +1.1 圈 */
    { ACT_STEPPER1, -3.28f },               /* 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 3号舵机 -> 0°（夹紧物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.1f },                /* 步进2 -1.1 圈 */
};
#define PLACE_RECOVER_RING1_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring1_actions) / sizeof(s_place_recover_ring1_actions[0])))

/* 圆环3的回收动作（只从圆环取回物料） */
static const SeqAction_t s_place_recover_ring3_actions[] =
{
    { ACT_SERVO1,   30.0f },                /* 1号舵机 -> 30° */
    { ACT_STEPPER2, 1.9f },                 /* 步进2 +1.9 圈 */
    { ACT_STEPPER1, -3.28f },               /* 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 3号舵机 -> 0°（夹紧物料） */
    { ACT_STEPPER1, 3.28f },                /* 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.9f },                /* 步进2 -1.9 圈 */
};
#define PLACE_RECOVER_RING3_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring3_actions) / sizeof(s_place_recover_ring3_actions[0])))

/* ===== 回收后把物料放回车上槽位的动作 =====
   与获取动作走同样的槽位位置，区别是 3 号舵机用 40° 松开物料。 */
static const SeqAction_t s_place_put1_actions[] =
{
    { ACT_SERVO1,   298.0f },               /* 1号舵机 -> 298° */
    { ACT_STEPPER1, -0.5f },                /* 步进1 下降 -0.5 圈 */
    { ACT_SERVO3,   40.0f },                /* 3号舵机 -> 40°（松开物料） */
    { ACT_STEPPER1, 0.5f },                 /* 步进1 升回 +0.5 圈 */
};
#define PLACE_PUT1_ACTION_COUNT  ((u8)(sizeof(s_place_put1_actions) / sizeof(s_place_put1_actions[0])))

static const SeqAction_t s_place_put2_actions[] =
{
    { ACT_SERVO1,   265.0f },               /* 第 2 个槽位 */
    { ACT_STEPPER2, 0.2f },                 /* 步进2 移到第2个物料位置 */
    { ACT_STEPPER1, -0.5f },
    { ACT_SERVO3,   40.0f },
    { ACT_STEPPER1, 0.5f },
    { ACT_STEPPER2, -0.2f },                /* 步进2 转回原来的位置/角度 */
};
#define PLACE_PUT2_ACTION_COUNT  ((u8)(sizeof(s_place_put2_actions) / sizeof(s_place_put2_actions[0])))

static const SeqAction_t s_place_put3_actions[] =
{
    { ACT_SERVO1,   234.0f },               /* 第 3 个槽位 */
    { ACT_STEPPER2, 0.8f },                 /* 步进2 移到第3个物料位置 */
    { ACT_STEPPER1, -0.5f },
    { ACT_SERVO3,   40.0f },
    { ACT_STEPPER1, 0.5f },
    { ACT_STEPPER2, -0.8f },                /* 步进2 转回原来的位置/角度 */
};
#define PLACE_PUT3_ACTION_COUNT  ((u8)(sizeof(s_place_put3_actions) / sizeof(s_place_put3_actions[0])))



/* 执行一条放置动作：步进等转完，舵机等 PLACE_SERVO_GAP_MS */
static void Place_DoAction(const SeqParams_t *p, const SeqAction_t *a, u8 blocking)
{
    u8 kind;
    SeqAction_t act;
    float prev_ang;
    float target_ang;
    float delta;

    act = *a;
    // 2号舵机原放置角度覆盖逻辑已停用（新舵机另有用途）：
    // if (act.kind == ACT_SERVO2)
    // {
    //     act.value = s_place_servo2_deg;
    // }

    kind = act.kind;
    prev_ang   = 0.0f;
    target_ang = act.value;
    if (kind == ACT_SERVO1)
    {
        prev_ang = Servo_GetAngle(SERVO_1);
    }
    else if (kind == ACT_SERVO3)
    {
        prev_ang = Servo_GetAngle(SERVO_3);
        if (target_ang < GRAB_SERVO3_CLOSE_DEG)
        {
            target_ang = GRAB_SERVO3_CLOSE_DEG;
        }
    }

    if ((kind == ACT_STEPPER1) || (kind == ACT_STEPPER2))
    {
        /* 圆环3 放置/回收用和原料区一样的阻塞串行版本：调用就等它转完，
           不和另一轴重叠。其他圆环仍走非阻塞异步，相邻两轴可同时动。 */
        StepperAxis_t axis;
        uint8_t mask;
        u32 freq;

        if (blocking != 0U)
        {
            KeySeq_DoAction(p, &act);
            s_place_step_mask = 0U;
            s_place_axis1_rising = ((kind == ACT_STEPPER1) && (act.value > 0.0f)) ? 1U : 0U;
            s_place_act_tick  = Tick_Get();
            s_place_act_busy  = 1U;
            s_place_act_axis  = (kind == ACT_STEPPER1) ? 1U : 2U;
            return;
        }

        if (kind == ACT_STEPPER1)
        {
            axis = STEPPER_AXIS_1;
            mask = 0x01U;
            freq = GRAB_STEP1_FREQ_HZ;
            if (act.value > 0.0f)
            {
                freq = GRAB_STEP1_FREQ_UP_HZ;
                s_place_axis1_rising = 1U;
            }
            else
            {
                s_place_axis1_rising = 0U;
                if (act.value <= -GRAB_STEP1_LONG_REVS)
                {
                    freq = GRAB_STEP1_FREQ_LONG_HZ;
                }
            }
        }
        else
        {
            axis = STEPPER_AXIS_2;
            mask = 0x02U;
            freq = p->step_freq_hz;
        }

        if (s_place_step_mask == 0U)
        {
            s_place_step_was_busy  = 0U;
            s_place_step_stop_tick = Tick_Get();
        }
        (void)Stepper_TurnRevsAsync(axis, act.value, freq);
        s_place_step_mask |= mask;
        s_place_act_tick  = Tick_Get();
        s_place_act_busy  = 1U;
        s_place_act_axis  = (u8)((axis == STEPPER_AXIS_1) ? 1U : 2U);
        return;
    }

    KeySeq_DoAction(p, &act);

    s_place_act_tick = Tick_Get();
    s_place_act_busy = 1U;
    s_place_act_axis = 0U;      /* 舵机：按转角等它停稳，再执行下一个电机 */
    {
        delta = target_ang - prev_ang;
        if (delta < 0.0f) { delta = -delta; }
        if (kind == ACT_SERVO3)
        {
            s_place_servo_gap_ms = PLACE_SERVO_GAP_FAST_MS + (u32)(delta * (float)PLACE_SERVO_DEG_MS);
        }
        else if (kind == ACT_SERVO1)
        {
            /* 获取第1个物料 / 放回车上第1个槽位要转 200 多度，按更慢的每度等待，
               确保舵机1到位后步进电机1才下降；其他放置动作维持原来的间隔。 */
            if (s_place_big_servo1 != 0U)
            {
                s_place_servo_gap_ms = PLACE_SERVO_GAP_MS
                                     + (u32)(delta * (float)PLACE_BIG_SERVO1_DEG_MS);
            }
            else
            {
                s_place_servo_gap_ms = PLACE_SERVO_GAP_MS
                                     + (u32)(delta * (float)PLACE_SERVO_DEG_MS);
            }
        }
        else
        {
            s_place_servo_gap_ms = PLACE_SERVO_GAP_MS;
        }
    }
}

/* 上一条放置动作是否还在进行 */
static u8 Place_WaitBusy(void)
{
    u8 busy = 0U;

    (void)s_place_act_axis;
    Stepper_AsyncTask();            /* 更新正在跑的步进加减速 */

    if (s_place_step_mask != 0U)
    {
        if (((s_place_step_mask & 0x01U) != 0U) &&
            (Stepper_IsBusy(STEPPER_AXIS_1) != 0U))
        {
            busy = 1U;
        }
        if (((s_place_step_mask & 0x02U) != 0U) &&
            (Stepper_IsBusy(STEPPER_AXIS_2) != 0U))
        {
            busy = 1U;
        }

        if (busy != 0U)
        {
            s_place_step_was_busy = 1U;
            return 1U;
        }

        /* 两轴都彻底停下了，才开始算停稳等待，再允许下一条动作 */
        if (s_place_step_was_busy != 0U)
        {
            s_place_step_was_busy  = 0U;
            s_place_step_stop_tick = Tick_Get();
        }
        if (Tick_Elapsed(s_place_step_stop_tick) < PLACE_STEPPER_SETTLE_MS)
        {
            return 1U;
        }

        s_place_step_mask = 0U;
        s_place_axis1_rising = 0U;
        s_place_act_axis  = 0U;
        return 0U;
    }

    if (s_place_act_axis != 0U)
    {
        /* 阻塞串行步进（圆环3）：转完后再等 PLACE_STEPPER_SETTLE_MS */
        if (Tick_Elapsed(s_place_act_tick) < PLACE_STEPPER_SETTLE_MS)
        {
            return 1U;
        }
        s_place_axis1_rising = 0U;
        return 0U;
    }

    return (Tick_Elapsed(s_place_act_tick) < s_place_servo_gap_ms) ? 1U : 0U;
}

/* 圆环3 相关的放置/回收动作表（松料后步进1先抬、步进2晚一点再转，防卡） */
static u8 Place_IsRing3Table(const SeqAction_t *acts)
{
    if ((acts == s_place_ring3_actions) ||
        (acts == s_place_store2_ring3_actions) ||
        (acts == s_place_recover_ring3_actions))
    {
        return 1U;
    }
    return 0U;
}

/* 获取物料动作表（只在“获取第 1/2/3 个物料”时让 1 号步进上升期间禁止 2 号步进同时转） */
static u8 Place_IsGetTable(const SeqAction_t *acts)
{
    if ((acts == s_place_get1_actions) ||
        (acts == s_place_get2_actions) ||
        (acts == s_place_get3_actions))
    {
        return 1U;
    }
    return 0U;
}

/* 需要给 1 号舵机更长时间到位的动作表：获取物料 / 放回车上槽位。
   这两个阶段都要先把大臂转到槽位上方，步进 1 再下降，否则会卡掉物料。 */
static u8 Place_IsCarryTable(const SeqAction_t *acts)
{
    if ((Place_IsGetTable(acts) != 0U) ||
        (acts == s_place_put1_actions) ||
        (acts == s_place_put2_actions) ||
        (acts == s_place_put3_actions))
    {
        return 1U;
    }
    return 0U;
}

/* 测试模式：不跑三圆对位，直接按给定动作表执行 */
static u8 Place_RunActions(const SeqAction_t *acts, u8 count, const SeqParams_t *p)
{
    Hold_Service();        /* 没在动就锁轮，在动就放开 */
    s_place_big_servo1 = Place_IsCarryTable(acts);

    if (s_place_act_busy != 0U)
    {
        if (Place_WaitBusy() != 0U)
        {
            /* 当前还在动的是步进，且下一个动作正好是另一个轴的步进：
               不等它停，立刻把另一轴也启动，让 1 号/2 号同时动。
               圆环3 放置/回收（含第二轮暂存区）不重叠，等上一条完全停稳
               再执行下一条，避免卡步进。 */
            if ((Place_IsRing3Table(acts) == 0U) &&
                (s_place_step_mask != 0U) && (s_place_act_idx < count) &&
                ((acts[s_place_act_idx].kind == ACT_STEPPER1) ||
                 (acts[s_place_act_idx].kind == ACT_STEPPER2)))
            {
                u8 next_mask = (acts[s_place_act_idx].kind == ACT_STEPPER1)
                             ? 0x01U : 0x02U;
                /* 只在“获取物料”动作表里：1号步进上升期间不许2号步进转，
                   抓完抬升时同时转会让物料倾斜；圆环放置/回收等仍按原来的并行 */
                u8 wait_axis1_up = ((Place_IsGetTable(acts) != 0U) &&
                                    (s_place_axis1_rising != 0U) &&
                                    ((s_place_step_mask & 0x01U) != 0U) &&
                                    (acts[s_place_act_idx].kind == ACT_STEPPER2))
                                 ? 1U : 0U;
                if ((wait_axis1_up == 0U) &&
                    ((s_place_step_mask & next_mask) == 0U))
                {
                    Place_DoAction(p, &acts[s_place_act_idx],
                                   Place_IsRing3Table(acts));
                    s_place_act_idx++;
                }
            }
            return 0U;
        }
        s_place_act_busy  = 0U;
        s_place_step_mask = 0U;
    }

    if (s_place_act_idx >= count)
    {
        return 1U;
    }

    Place_DoAction(p, &acts[s_place_act_idx], Place_IsRing3Table(acts));
    s_place_act_idx++;
    return 0U;
}


static u8 Place_RunRing2Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_ring2_actions, PLACE_RING2_ACTION_COUNT, p);
}

static u8 Place_RunRing1Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_ring1_actions, PLACE_RING1_ACTION_COUNT, p);
}

static u8 Place_RunRing3Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_ring3_actions, PLACE_RING3_ACTION_COUNT, p);
}

static u8 Place_RunStore2Ring2Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_store2_ring2_actions, PLACE_STORE2_RING2_ACTION_COUNT, p);
}

static u8 Place_RunStore2Ring1Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_store2_ring1_actions, PLACE_STORE2_RING1_ACTION_COUNT, p);
}

static u8 Place_RunStore2Ring3Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_store2_ring3_actions, PLACE_STORE2_RING3_ACTION_COUNT, p);
}

static u8 Place_RunRecoverRing2Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_recover_ring2_actions, PLACE_RECOVER_RING2_ACTION_COUNT, p);
}

static u8 Place_RunRecoverRing1Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_recover_ring1_actions, PLACE_RECOVER_RING1_ACTION_COUNT, p);
}

static u8 Place_RunRecoverRing3Actions(const SeqParams_t *p)
{
    return Place_RunActions(s_place_recover_ring3_actions, PLACE_RECOVER_RING3_ACTION_COUNT, p);
}


/* 放置/回收动作序列（视觉对位完成后或测试模式直接调用）：
   phase 2 = 获取物料，phase 1 = 执行放置表/回收表，phase 3 = 回收后放到车上。
   skip_recover = 1 时只执行 3 个放置（暂存区）；store2 = 1 时放置用第二轮暂存区专用表。
   返回 1 = 整个序列完成。 */
static u8 Place_RunSeqTask(const SeqParams_t *p, u8 skip_recover, u8 store2)
{
    u8 done;
    u8 ring;
    u8 ri;

    if (s_place_seq_idx >= (skip_recover ? PLACE_ORDER_COUNT : (2U * PLACE_ORDER_COUNT)))
    {
        return 1U;
    }

    /* 阶段 4：圆环对位完成后先把 3 号舵机摆到 40° */
    if (s_place_phase == 4U)
    {
        done = Place_RunActions(s_place_prep_actions, PLACE_PREP_ACTION_COUNT, p);
        if (done != 0U)
        {
            s_place_act_idx  = 0U;
            s_place_act_busy = 0U;
            s_place_act_axis = 0U;
            s_place_phase    = 2U;   /* 接着获取第一个物料 */
        }
        return 0U;
    }

    /* 阶段 2：按放置顺序获取第 1/2/3 个物料 */
    if (s_place_phase == 2U)
    {
        if (s_place_seq_idx == 0U)
        {
            done = Place_RunActions(s_place_get1_actions, PLACE_GET1_ACTION_COUNT, p);
        }
        else if (s_place_seq_idx == 1U)
        {
            done = Place_RunActions(s_place_get2_actions, PLACE_GET2_ACTION_COUNT, p);
        }
        else
        {
            done = Place_RunActions(s_place_get3_actions, PLACE_GET3_ACTION_COUNT, p);
        }

        if (done != 0U)
        {
            s_place_act_idx  = 0U;
            s_place_act_busy = 0U;
            s_place_act_axis = 0U;
            s_place_phase    = 1U;   /* 获取完再看该放哪个圆环 */
        }
        return 0U;
    }

    /* 阶段 3：回收动作完成后，把物料放到车上对应槽位 */
    if (s_place_phase == 3U)
    {
        ri = (u8)(s_place_seq_idx - PLACE_ORDER_COUNT);
        if (ri == 0U)
        {
            done = Place_RunActions(s_place_put1_actions, PLACE_PUT1_ACTION_COUNT, p);
        }
        else if (ri == 1U)
        {
            done = Place_RunActions(s_place_put2_actions, PLACE_PUT2_ACTION_COUNT, p);
        }
        else
        {
            done = Place_RunActions(s_place_put3_actions, PLACE_PUT3_ACTION_COUNT, p);
        }

        if (done != 0U)
        {
            s_place_act_idx  = 0U;
            s_place_act_busy = 0U;
            s_place_act_axis = 0U;
            s_place_seq_idx++;
            s_place_phase = 1U;
        }
        return 0U;
    }

    /* 阶段 1：执行放置表和回收表 */
    if (s_place_seq_idx < PLACE_ORDER_COUNT)
    {
        ring = s_place_order[s_place_seq_idx];
        // s_place_servo2_deg = PLACE_SERVO2_DEG(s_place_seq_idx);   /* 2号舵机原放置逻辑已停用 */
        if (store2 != 0U)
        {
            if (ring == 2U)
            {
                done = Place_RunStore2Ring2Actions(p);
            }
            else if (ring == 1U)
            {
                done = Place_RunStore2Ring1Actions(p);
            }
            else
            {
                done = Place_RunStore2Ring3Actions(p);
            }
        }
        else
        {
            if (ring == 2U)
            {
                done = Place_RunRing2Actions(p);
            }
            else if (ring == 1U)
            {
                done = Place_RunRing1Actions(p);
            }
            else
            {
                done = Place_RunRing3Actions(p);
            }
        }
    }
    else
    {
        ri   = (u8)(s_place_seq_idx - PLACE_ORDER_COUNT);
        ring = s_place_order[ri];
        // s_place_servo2_deg = PLACE_SERVO2_DEG(ri);               /* 2号舵机原放置逻辑已停用 */
        if (ring == 2U)
        {
            done = Place_RunRecoverRing2Actions(p);
        }
        else if (ring == 1U)
        {
            done = Place_RunRecoverRing1Actions(p);
        }
        else
        {
            done = Place_RunRecoverRing3Actions(p);
        }
    }

    if (done != 0U)
    {
        s_place_act_idx  = 0U;
        s_place_act_busy = 0U;
        s_place_act_axis = 0U;
        if (s_place_seq_idx < PLACE_ORDER_COUNT)
        {
            s_place_seq_idx++;
            if (s_place_seq_idx < PLACE_ORDER_COUNT)
            {
                s_place_phase = 2U;  /* 下一个物料：先获取再选圆环 */
            }
        }
        else
        {
            s_place_phase = 3U;      /* 回收完：把物料放到车上 */
        }
    }
    return 0U;
}

/* 不做三圆视觉对位，直接按 s_place_order[] 执行 3 个放置 + 3 个回收。
   用于抓取测试后单独调放置动作；返回 1 = 全部动作完成。 */
u8 Place_RunNoAlignTask(const SeqParams_t *p)
{
    if (s_place_started == 0U)
    {
        Place_LoadQR(s_place_round);
        Place_Reset();
        s_place_skip_recover = 0U;   /* 粗加工区：3 个放置 + 3 个回收 */
        s_place_started      = 1U;
        s_place_phase        = 2U;   /* 先执行获取物料动作 */
        s_place_act_idx      = 0U;
        s_place_act_busy     = 0U;
        s_place_act_axis     = 0U;
        s_place_seq_idx      = 0U;
        return 0U;
    }

    if (Place_RunSeqTask(p, 0U, 0U) != 0U)
    {
        Hold_Release();
        Mecanum_Stop();
        Place_Reset();
        return 1U;
    }
    return 0U;
}

/* 机械臂动作做完以后，把车头转回对位完成时记下的角度。
   返回 1 = 已经到位（或不用转），0 = 还在转 */
u8 Place_TurnBack(void)
{
    float delta;

    if (s_place_yaw_ok == 0U)
    {
        return 1U;
    }

    if (s_place_tb_started == 0U)
    {
        delta = s_place_yaw - CarPID_GetYaw();
        while (delta > 180.0f)  { delta -= 360.0f; }
        while (delta < -180.0f) { delta += 360.0f; }

        if ((delta <= GRAB_RETURN_TOL_DEG) && (delta >= -GRAB_RETURN_TOL_DEG))
        {
            return 1U;              /* 没偏，不用转 */
        }

        if (CarPID_TurnAngleFine(delta, GRAB_RETURN_SPEED) == 0U)
        {
            return 1U;              /* IMU 没准备好，转不了，别卡死 */
        }

        s_place_tb_started = 1U;
        return 0U;
    }

    if (CarPID_GetState() == CARPID_RUNNING)
    {
        return 0U;
    }

    s_place_tb_started = 0U;
    return 1U;
}

u8 Place_Task(const SeqParams_t *p)
{
    s16 cx[3];
    s16 cy[3];
    s16 mx;
    s16 my;
    u8  store2;
    s32 dx;
    s32 tilt;
    s32 yerr;
    s32 xerr;
    u8  side_ok;
    u8  pos_ok;
    u8  ang_ok;
    u8  left_ok;
    u8  mid_ok;
    u8  right_ok;
    s32 min_dx;
    s32 step;
    s32 cmd;
    s16 spd;
    float ang;
    float aerr;

    /* 锁轮只在放置动作阶段开：对位阶段（s_place_phase == 0）是 CarPID 在挪车，
       这段时间放开，免得和纠正逻辑打架。 */
    if (s_place_phase == 0U)
    {
        Hold_Release();
    }
    else
    {
        Hold_Service();
    }

    /* 第二轮暂存区：圆环被第一轮物料挡住，只用车中间那个 2 号物料对位 */
    store2 = (((s_place_skip_recover != 0U) && (s_place_round != 0U)) ? 1U : 0U);

    if (s_place_started == 0U)
    {
        Place_LoadQR(s_place_round);
        Place_Reset();
        s_place_yaw_ok     = 0U;   /* 上一个站点记的角度作废，别拿去回正 */
        s_place_started    = 1U;
        s_place_start_tick = Tick_Get();
        s_place_frames     = (store2 != 0U) ? MaixCAM_FrameCount() : MaixCAM_CircleFrames();
        s_place_last_circle_tick = Tick_Get();
        return 0U;
    }


    /* 对位完成之后：按获取→放置→回收→放到车上的顺序执行动作；全部跑完才返回 1 */
    if (s_place_phase != 0U)
    {
        if (Place_RunSeqTask(p, s_place_skip_recover, store2) != 0U)
        {
            Hold_Release();
            Mecanum_Stop();
            return 1U;   /* 批次不在这里切：s_place_round 在每次原料抓取时按批次设好 */
        }
        return 0U;
    }

    if (CarPID_GetState() == CARPID_RUNNING)
    {
        return 0U;                      /* 上一次修正还没走完 */
    }

    /* 对位超过 12 秒仍未完成：不再等圆环，直接进入放置，避免一直 RING_OFF 不动作 */
    /* 没对完位不执行放置动作：原来 12 秒超时会不管误差直接放，误差太大 */

    if (store2 != 0U)
    {
        /* 只等 2 号物料的单个坐标；方向不纠，所以左右两个圆直接给 30000 */
        if ((MaixCAM_HasTarget() == 0U) || (MaixCAM_FrameCount() == s_place_frames))
        {
            if (Tick_Elapsed(s_place_last_circle_tick) >= PLACE_WAIT_TIMEOUT_MS)
            {
                return 1U;              /* 一直没看到 2 号物料，放弃对位 */
            }
            return 0U;
        }
        s_place_frames = MaixCAM_FrameCount();
        s_place_last_circle_tick = Tick_Get();

        MaixCAM_GetCoord(&mx, &my);
        cx[0] = 30000; cy[0] = 30000;
        cx[1] = mx;    cy[1] = my;
        cx[2] = 30000; cy[2] = 30000;
    }
    else
    {
        if ((MaixCAM_HasCircles() == 0U) || (MaixCAM_CircleFrames() == s_place_frames))
        {
            /* 连续 PLACE_WAIT_TIMEOUT_MS 收不到有效圆环帧才放弃；对位拖久一点不算 */
            if (Tick_Elapsed(s_place_last_circle_tick) >= PLACE_WAIT_TIMEOUT_MS)
            {
                return 1U;              /* 一直凑不齐圆，放弃对位 */
            }
            return 0U;                  /* 等新的一帧圆坐标 */
        }
        s_place_frames = MaixCAM_CircleFrames();
        s_place_last_circle_tick = Tick_Get();

        MaixCAM_GetCircles(cx, cy);
    }

    /* 车走完还会晃一下：画面没停稳之前读到的误差都是假的，越纠越乱 */
    if (Place_Still(cx, cy) == 0U)
    {
        return 0U;
    }

    /* 三个圆任意两个有效就能算水平角：优先左右（基线最长），
       左右缺一个时用中间+剩下那一边，避免一个圆短暂出画面就永远判不了角度 */
    left_ok  = (((cx[0] != 30000) && (cy[0] != 30000))) ? 1U : 0U;
    mid_ok   = (((cx[1] != 30000) && (cy[1] != 30000))) ? 1U : 0U;
    right_ok = (((cx[2] != 30000) && (cy[2] != 30000))) ? 1U : 0U;

    yerr = (s32)cy[1] - PLACE_TARGET_Y; /* 中间圆的圆心 y：离车距离 */
    xerr = (s32)cx[1] - PLACE_TARGET_X; /* 中间圆的圆心 x：沿排方向的位置 */

    side_ok = 0U;
    min_dx  = 60;
    ang     = 0.0f;

    if ((left_ok != 0U) && (right_ok != 0U))
    {
        dx   = (s32)cx[2] - (s32)cx[0];
        tilt = (s32)cy[2] - (s32)cy[0];
        side_ok = 1U;
    }
    else if ((left_ok != 0U) && (mid_ok != 0U))
    {
        dx   = (s32)cx[1] - (s32)cx[0];
        tilt = (s32)cy[1] - (s32)cy[0];
        min_dx  = 40;
        side_ok = 1U;
    }
    else if ((mid_ok != 0U) && (right_ok != 0U))
    {
        dx   = (s32)cx[2] - (s32)cx[1];
        tilt = (s32)cy[2] - (s32)cy[1];
        min_dx  = 40;
        side_ok = 1U;
    }

    if (side_ok != 0U)
    {
        if (Demo_Abs(dx) < min_dx)
        {
            side_ok = 0U;               /* 两个点没沿水平排开，角度不可信 */
        }
        else
        {
            ang = ((float)tilt / (float)dx) * 57.29578f;
            if (ang > 45.0f)
            {
                ang = 45.0f;
            }
            if (ang < -45.0f)
            {
                ang = -45.0f;
            }
        }
    }

    /* 调试行：每 300ms 往摄像头发一次，屏幕上 RX 那行能直接看到 */
    if (Tick_Elapsed(s_place_dbg_tick) >= 300U)
    {
        s_place_dbg_tick = Tick_Get();
        Place_SendDebug(ang, yerr, xerr, s_place_moves);
    }

    pos_ok = ((Demo_Abs(yerr) <= PLACE_TOL_PX) &&
              (Demo_Abs(xerr) <= PLACE_TOL_PX)) ? 1U : 0U;
    /* 只看到中间圆环时算不出水平角，直接按角度合格处理；
       否则 side_ok 一直为 0，对位永远不完成，也就不会进入放置 */
    ang_ok = ((side_ok == 0U) ||
              ((ang <= PLACE_TILT_TOL_DEG) &&
               (ang >= -PLACE_TILT_TOL_DEG))) ? 1U : 0U;

    /* 【关键】位置到了但两边圆的倾角还没量到，不能算完成，
       否则会在“斜着”的状态下直接结束（原来的 bug） */
    /* 对位卡住时兜底：中间圆环还在、时间超过 12 秒，就直接执行放置 */
    if ((Demo_Abs(xerr) <= 4) && (Demo_Abs(yerr) <= 4) &&
        (Tick_Elapsed(s_place_start_tick) >= PLACE_ALIGN_FALLBACK_MS))
    {
        s_place_phase    = 4U;   /* 先让3号舵机到 40° 再获取物料 */
        s_place_act_idx  = 0U;
        s_place_act_busy = 0U;
        s_place_act_axis = 0U;
        s_place_seq_idx  = 0U;
        return 0U;
    }

    if ((pos_ok != 0U) && (ang_ok != 0U))
    {
        /* 纠正完成：以这一刻的车头为基准。机械臂动作期间车基本不动，
           所以正常情况下回正量接近 0，不会出现莫名其妙的转向。 */
        s_place_yaw    = CarPID_GetYaw();
        s_place_yaw_ok = 1U;
        /* 对位完成：转入放置动作，动作跑完才返回 1 */
        s_place_phase    = 4U;   /* 先让3号舵机到 40° 再获取物料 */
        s_place_act_idx  = 0U;
        s_place_act_busy = 0U;
        s_place_act_axis = 0U;
        s_place_seq_idx = 0U;
        return 0U;
    }

    if (Tick_Elapsed(s_place_start_tick) >= PLACE_TOTAL_TIMEOUT_MS)
    {
        return 1U;                      /* 总超时：等不到数据也不能卡死 */
    }

    if (s_place_moves >= PLACE_MAX_MOVES)
    {
        return 1U;                      /* 修正太多次，别卡死 */
    }

    if ((side_ok != 0U) && ((ang > PLACE_TILT_TOL_DEG) || (ang < -PLACE_TILT_TOL_DEG)))
    {
        s_place_moves++;
        aerr = (ang > 0.0f) ? ang : -ang;

        /* 按上一次转完的实际效果校准：转过头就收增益，越转越大就翻方向 */
        if ((s_place_last_axis == 1U) && (s_place_have_prev != 0U))
        {
            float prev_deg = (float)s_place_prev_tilt / 10.0f;
            float drop     = prev_deg - aerr;

            if ((s_place_prev_ang * ang) < 0.0f)
            {
                s_place_gain_ang *= 0.8f;           /* 转过零：走过头了 */
            }
            else if ((drop < -0.8f) && (prev_deg > 1.5f))
            {
                s_place_turn_dir = (s16)(-s_place_turn_dir);
                s_place_gain_ang *= 0.7f;           /* 越转越大：方向反了 */
            }
            else if (drop > 0.15f)
            {
                float g = s_place_last_turn / drop;
                if (g < 0.5f) { g = 0.5f; }
                if (g > 3.0f) { g = 3.0f; }
                s_place_gain_ang = 0.5f * s_place_gain_ang + 0.5f * g;
            }
            else
            {
                s_place_gain_ang *= 0.9f;           /* 基本没效果 */
            }

            if (s_place_gain_ang < 0.5f) { s_place_gain_ang = 0.5f; }
            if (s_place_gain_ang > 3.0f) { s_place_gain_ang = 3.0f; }
        }

        s_place_prev_tilt = (s32)(aerr * 10.0f);
        s_place_prev_ang  = ang;
        s_place_have_prev = 1U;

        ang = ang * (float)s_place_turn_dir * s_place_gain_ang;
        if (ang > PLACE_TURN_MAX_DEG)
        {
            ang = PLACE_TURN_MAX_DEG;
        }
        if (ang < -PLACE_TURN_MAX_DEG)
        {
            ang = -PLACE_TURN_MAX_DEG;
        }
        if ((ang < PLACE_TURN_MIN_DEG) && (ang > -PLACE_TURN_MIN_DEG))
        {
            ang = (ang >= 0.0f) ? PLACE_TURN_MIN_DEG : -PLACE_TURN_MIN_DEG;
        }

        (void)CarPID_TurnAngleFine(ang, PLACE_TURN_SPEED);   /* 小角度走精细模式，1° 也会真的转 */
        s_place_last_turn = (ang > 0.0f) ? ang : -ang;
        s_place_last_axis = 1U;
    }
    else if ((Demo_Abs(yerr) > PLACE_TOL_PX) &&
             (Demo_Abs(yerr) >= Demo_Abs(xerr)))
    {
        s_place_moves++;
        {
            s32 now_px = Demo_Abs(yerr);

            /* 同样按上一次的实际效果校准“像素->毫米”，方向反了自动翻 */
            if ((s_place_last_axis == 2U) && (s_place_have_y != 0U))
            {
                s32 prev_px = Demo_Abs(s_place_prev_y);
                s32 drop    = prev_px - now_px;

                if (((s_place_prev_y > 0) && (yerr < 0)) ||
                    ((s_place_prev_y < 0) && (yerr > 0)))
                {
                    s_place_gain_y *= 0.6f;             /* 过零：走过头了 */
                }
                else if ((drop < -4) && (prev_px > 12))
                {
                    s_place_gain_y *= 0.5f;           /* 越走越远：只减小增益，不翻方向 */
                }
                else if (drop > 2)
                {
                    float g = (float)s_place_last_step / (float)drop;
                    if (g < 0.05f) { g = 0.05f; }
                    if (g > 2.00f) { g = 2.00f; }
                    s_place_gain_y = 0.5f * s_place_gain_y + 0.5f * g;
                }
                else
                {
                    s_place_gain_y *= 0.98f;          /* 小变化不降太多增益 */
                }

                if (s_place_gain_y < 0.08f) { s_place_gain_y = 0.08f; }
                if (s_place_gain_y > PLACE_GAIN_MAX) { s_place_gain_y = PLACE_GAIN_MAX; }
            }

            s_place_prev_y = yerr;
            s_place_have_y = 1U;

            step = (s32)((float)now_px * s_place_gain_y);
            if (step > PLACE_STEP_MAX_MM) { step = PLACE_STEP_MAX_MM; }
            if (step < PLACE_STEP_MIN_MM) { step = PLACE_STEP_MIN_MM; }

            /* 步子小就慢点走，别一窜一窜 */
            spd = (s16)(PLACE_SPEED_MIN + step * 2);
            if (spd > (s16)PLACE_SPEED) { spd = (s16)PLACE_SPEED; }

            /* CarPID 距离环剩 CAR_PID_STOP_MM(5mm) 就判定到位，指令要先补上这 5mm，
               否则误差只有几个像素（<5mm）时，小步长会被直接判到位，车根本不动。 */
            cmd = step + (s32)CAR_PID_STOP_MM;
            (void)CarPID_StrafeDistance(
                ((yerr < 0) ? -cmd : cmd) * (s32)s_place_y_dir, spd);
            s_place_last_step = step;
            s_place_last_axis = 2U;
        }
    }
    else if (Demo_Abs(xerr) > PLACE_TOL_PX)
    {
        s_place_moves++;
        {
            s32 now_px = Demo_Abs(xerr);

            if ((s_place_last_axis == 3U) && (s_place_have_x != 0U))
            {
                s32 prev_px = Demo_Abs(s_place_prev_x);
                s32 drop    = prev_px - now_px;

                if (((s_place_prev_x > 0) && (xerr < 0)) ||
                    ((s_place_prev_x < 0) && (xerr > 0)))
                {
                    s_place_gain_x *= 0.6f;
                }
                else if ((drop < -4) && (prev_px > 12))
                {
                    s_place_gain_x *= 0.5f;           /* 越走越远：只减小增益，不翻方向 */
                }
                else if (drop > 2)
                {
                    float g = (float)s_place_last_step / (float)drop;
                    if (g < 0.05f) { g = 0.05f; }
                    if (g > 2.00f) { g = 2.00f; }
                    s_place_gain_x = 0.5f * s_place_gain_x + 0.5f * g;
                }
                else
                {
                    s_place_gain_x *= 0.98f;          /* 小变化不降太多增益 */
                }

                if (s_place_gain_x < 0.08f) { s_place_gain_x = 0.08f; }
                if (s_place_gain_x > PLACE_GAIN_MAX) { s_place_gain_x = PLACE_GAIN_MAX; }
            }

            s_place_prev_x = xerr;
            s_place_have_x = 1U;

            step = (s32)((float)now_px * s_place_gain_x);
            if (step > PLACE_STEP_MAX_MM_X) { step = PLACE_STEP_MAX_MM_X; }
            if (step < PLACE_STEP_MIN_MM) { step = PLACE_STEP_MIN_MM; }

            spd = (s16)(PLACE_SPEED_MIN + step * 2);
            if (spd > (s16)PLACE_SPEED) { spd = (s16)PLACE_SPEED; }

            cmd = step + (s32)CAR_PID_STOP_MM;
            (void)CarPID_DriveDistance(
                ((xerr < 0) ? -cmd : cmd) * (s32)s_place_x_dir, spd);
            s_place_last_step = step;
            s_place_last_axis = 3U;
        }
    }
    else
    {
        /* 位置都在死区了，就差两边圆的数据来判断水平：等下一帧 */
        return 0U;
    }

    s_place_still_init = 0U;            /* 车要动了，重新判停稳 */
    return 0U;
}


#if GRAB_PLACE_TEST_ENABLE
#define TEST_IDLE        0U
#define TEST_GRAB        1U
#define TEST_STEP        2U
#define TEST_WAIT_PLACE  3U
#define TEST_PLACE       4U
#define TEST_RECOVER     5U
#define TEST_DONE        6U

static u8 s_test_state = TEST_IDLE;
static u8 s_test_place_idx = 0U; /* 当前放置顺序下标：0=第一个，1=第二个... */
static u8 s_test_recover_idx = 0U; /* 回收顺序下标 */
static u8 s_test_pass_done = 0U;   /* 1 = 三个放置+回收已完成 */

static void Test_Show(void)
{
    char buf[17];
    const char *s;
    u8 ring;

    ring = s_place_order[(s_test_state == TEST_RECOVER) ? s_test_recover_idx : s_test_place_idx];

    switch (s_test_state)
    {
        case TEST_GRAB:       s = "GRAB RUN";      break;
        case TEST_STEP:       s = "STEPPER";       break;
        case TEST_WAIT_PLACE: s = "K1: PLACE";     break;
        case TEST_PLACE:      s = (ring == 2U) ? "PLACE R2" : ((ring == 1U) ? "PLACE R1" : "PLACE R3"); break;
        case TEST_RECOVER:    s = (ring == 2U) ? "RECOVER R2" : ((ring == 1U) ? "RECOVER R1" : "RECOVER R3"); break;
        case TEST_DONE:       s = (s_test_pass_done != 0U) ? "ALL DONE K1" : "DONE K1=PLACE"; break;
        default:              s = "K1: GRAB";      break;
    }

    (void)sprintf(buf, "%-16s", s);
    buf[16] = '\0';
    OLED_IIC_ShowString(4, 1, buf);

    if (s_test_state == TEST_GRAB)
    {
        Grab_ShowDebug();
    }
}
#endif

