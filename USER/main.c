/**
  ******************************************************************************
  * @file    main.c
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
  *          分段执行 actions[] 第 3~13、14~24、25~36 条，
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

/*============================ 串口参数 ============================*/
/* 串口屏：先试 115200；如果屏是出厂 9600，把 SCREEN_UART_BAUD 改回 9600U */
#define SCREEN_UART_BAUD    115200U   /* 先按 115200 试；如果屏是出厂 9600，改回 9600U */

/* MaixCAM2 视觉模块走 USART3（PD8=TX / PD9=RX），115200 8N1。
   必须和 E:\MAIXCAM2代码\2-1 Color_YOLO通信.py 里的 UART_BAUD 一致 */
#define MAIXCAM_BAUD        115200U

/* 二维码模式：借用板载 K1（PA0），短按保留原来的步进/小车功能。
   长按 1.2 秒：自动 -> 手动（命令触发）并扫一次；手动时再长按扫一次。
   长按 3.0 秒：切回自动（连续）。
   注意：只改模块 RAM，不掉电保存；要保存就调 QR_SaveConfig()。 */

/*============================ 步进演示参数 ============================*/
/* 只改这里；HARDWARE/STEPPER 里的函数通过下面几个 const 变量取参数 */
#define STEPPER_DEMO_ENABLE     0       /* 0 = 用下面的 K1 动作序列；1 = 原来的 X42S 步进演示 */
#define STEPPER_DEMO_FREQ_HZ    8000U   /* 初始脉冲频率，固定使用；堵转不再自动降速 */
#define STEPPER_DEMO_REVS_M1    2.5f    /* 轴1 每按一下转的圈数，1.0 = 1 圈 */
#define STEPPER_DEMO_REVS_M2    -1.5f    /* 轴2 每按一下转的圈数，1.0 = 1 圈 */
#define STEPPER_AUTO_CORRECT    0       /* 0 = 默认不自动补脉冲；1 = 误差稳定且≤10°时补一次 */
/* ===== 抓取/放置单项测试模式 =====
   1 = 上电初始化后不跑 A* 导航，也不做视觉修正：
       K1 第一次：正常视觉对位 + 抓取 -> 抓完步进回位 -> 停；
       K1 后续：按 s_place_order 顺序放置（默认 2 -> 3 -> 1）
       三个放完后自动按同顺序回收；ALL DONE 后 K1 从第一个重来
   0 = 原来的 A* 导航流程（下面的代码保留，不删）。 */
#define GRAB_PLACE_TEST_ENABLE  0
#define TEST_GRAB_SKIP_ALIGN   0       /* 0 = 抓取前必须做视觉对位；1 = 调试时才跳过 */
#define TEST_AFTER_GRAB_AXIS    STEPPER_AXIS_1
#define TEST_AFTER_GRAB_REVS    (0.0f)    /* 抓完额外回位先关掉；抓取动作表最后已有步进2 -2.0，需要额外转再改 */

const u8    g_stepper_demo_enable  = STEPPER_DEMO_ENABLE;
const u32   g_stepper_demo_freq_hz = STEPPER_DEMO_FREQ_HZ;
const float g_stepper_demo_revs[2] = { STEPPER_DEMO_REVS_M1, STEPPER_DEMO_REVS_M2 };
const u8    g_stepper_auto_correct  = STEPPER_AUTO_CORRECT;

/*============================ 可调参数 ============================*/
#define TEST_DIST_MM       900     /* 状态 1 直行距离，单位 mm（900 = 0.9 米） */
#define S2_LINE_DIST_MM    900     /* 状态 2 直行距离，单位 mm */
#define TEST_SPEED_MM_S    350      /* 直行巡航速度，单位 mm/s，嫌快就改 250 */
#define OLED_PERIOD_MS     100U     /* 屏幕刷新间隔，单位 ms（10Hz；嫌快可以改 200 / 50） */
#define SEQ_STEP_GAP_MS    400U     /* 一步走完停这么多毫秒再走下一步（0 = 不停，直接接上） */

/* 步进演示的开关/圈数/频率在 main.c 顶部“步进演示参数”里改 */

/* 各段动作参数（状态表里引用，改这里就能换距离 / 角度 / 速度） */
#define DIAG_DIST_MM       251      /* 状态 1 斜走的距离，单位 mm（沿斜线走 251mm，约一个车轮周长） */
#define DIAG_SPEED_MM_S    200      /* 斜着走沿路线的速度上限，太快四个轮子会顶到 ±500 限幅 */
#define DIAG_SIDE_RIGHT    0        /* 0 = 向左前方斜走；想往右前方斜走就改成 1 */
#define TURN_ANGLE_DEG     (-90.0f) /* 状态 2 原地转的角度：负 = 顺时针，即向右转 90° */
#define TURN_SPEED_MM_S    200      /* 原地转的速度上限 */

/*============================ 搬运物料参数 ============================*/
/* 搬运物料相关的可调参数都集中在这里，调试时只改这一块。
   舵机角度单位：度；步进圈数单位：圈（负值 = 反转）。
   动作表 actions[] 在 main() 里，执行顺序就是数组顺序。 */

/* 步进电机速度（Hz）。跑太快丢步/堵转就调小，太慢就调大 */
#define GRAB_STEP_FREQ_HZ       12000U
/* 1 号步进是竖直上下运动，快了整车的反作用力和俯仰会把车架震起来，
   单独限速；2 号步进（水平/旋转）仍用上面的 12000。震就再往下调。 */
#define GRAB_STEP1_FREQ_HZ      10000U

/* 上电时三个舵机的初始角 */
#define GRAB_SERVO1_INIT_DEG    280.0f   /* 1 号舵机上电初始角 243°（PD12） */
#define GRAB_SERVO2_INIT_DEG    37.0f   /* 2 号舵机上电初始角 37°（PD13） */
#define GRAB_SERVO3_INIT_DEG    30.0f
/* 3 号舵机机械零位改到 15 度以后，夹紧动作统一按 15 度执行；
   动作表里原来的 0 度和 -10 度都会夹到 15 度，不用逐个改表。 */
#define GRAB_SERVO3_CLOSE_DEG   15.0f   /* 3 号舵机夹紧角度下限（机械零位 15 度） */

/* 视觉触发窗口：MaixCAM 目标中心进入这个范围才算到位
   （640x480 画面像素，原点在左上角） */
#define VISION_TARGET_X         320      /* 目标中心 X：画面正中 */
#define VISION_TARGET_Y         250      /* 目标中心 Y：画面正中 */
#define VISION_TOL_X            15       /* X 允许误差 ±15 像素 */
#define VISION_TOL_Y            10       /* Y 允许误差 ±10 像素 */

/* 每条舵机动作后等多久再执行下一条（ms），让舵机转到位；
   步进动作内部是阻塞的，转完才返回，不需要额外等 */
#define VISION_SERVO_GAP_FAST_MS 250U  /* 3号舵机只转 40~100 度，250ms 就到位 */
#define VISION_SERVO_GAP_MS     350U

/* 动作表循环：前 4 下只跑一次，之后从第 5 下开始循环，共 3 轮 */
#define SEQ_PASS_COUNT          3U
#define SEQ_LOOP_START          4U      /* 0-based：第 5 下开始循环 */

/* 二维码数据在 OLED 第 4 行保持显示的时间（ms） */
#define QR_OLED_HOLD_MS         8000U

/* 1 = 主循环里启用搬运物料按键流程；0 = 不启用，K1 归小车 PID 状态机 */
#define GRAB_SEQ_ENABLE         0

/* 1 = A* 导航演示（启停区 1 出发，K1 启动）；0 = 原来的小车 PID 状态演示 */
#define NAV_DEMO_ENABLE         1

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
static void Demo_Blink(u8 times)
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
static u8 Seq_Start(void)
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
static void Seq_Task(void)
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
static u8  s_qr_oled_active = 0U;
static u32 s_qr_oled_tick   = 0U;

static void Oled_Show(u8 force)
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
static u8  s_qr_trig_wait = 0U;     /* 1 = 等模式写完后补发触发命令 */
static u32 s_qr_trig_tick = 0U;
static u8  s_qr_led_on    = 0U;     /* 1 = 长按提示灯还亮着 */
static u32 s_qr_led_tick  = 0U;
static u8  s_qr_ok        = 0U;     /* 1 = 上电能和模块通讯 */
static u8  s_qr_boot_done = 0U;     /* 1 = 开机提示已经补发过 */
static u8  s_qr_manual_done = 0U;  /* 1 = 已识别到二维码并切到手动模式 */
static u32 s_qr_boot_tick = 0U;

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
static void QR_ParseGroups(const char *line)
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

static void QR_OledShow(const char *line)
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
        USART1_SendDataFrame(out);   /* 第 2 个 + 后插入 
，TJC 文本控件换行 */
    }
}

static void QR_Task(void)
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

    /* 长按后 LED2 亮 120ms，先不管二维码模块有没有接，按键一定有反应 */
    if ((s_qr_led_on != 0U) && (Tick_Elapsed(s_qr_led_tick) >= 120U))
    {
        LED2 = 1;
        s_qr_led_on = 0U;
    }

    if ((s_qr_trig_wait != 0U) && (Tick_Elapsed(s_qr_trig_tick) >= 50U))
    {
        QR_TriggerOnce();
        s_qr_trig_wait = 0U;
    }

    if (QR_GetLine(line, (int)sizeof(line)) > 0)
    {
        QR_ParseGroups(line);       /* 拆出 4 组任务码，抓取时发给摄像头 */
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

/*============================ 二维码长按 ============================*/
/* PA0（K1）短按还是原来的步进/小车功能；长按走这里：
   按住 1.2s：自动 -> 手动（命令触发）并扫一次；手动时再长按扫一次。
   按住 3.0s：切回自动（连续）。
   模式只写 RAM，掉电不保存；要保存就调 QR_SaveConfig()。 */
static void QR_KeyLongPress(u8 stage)
{
    static u8 manual = 0U;      /* 0 = 自动，1 = 手动 */
    const char *msg;

    /* 不管模块有没有接，先给一个看得见的反馈 */
    s_qr_boot_done = 1U;            /* 手动提示优先，别被开机提示盖掉 */
    LED2 = 0;
    s_qr_led_on   = 1U;
    s_qr_led_tick = Tick_Get();

    if (stage == 2U)
    {
        msg = "AUTO";
    }
    else if (manual == 0U)
    {
        msg = "MANUAL";
    }
    else
    {
        msg = "SCAN";
    }

    /* OLED 第 4 行也显示，没串口屏也能看到按键反馈 */
    s_qr_oled_active = 1U;
    s_qr_oled_tick   = Tick_Get();
    QR_OledShow(msg);

    if (stage == 1U)
    {
        if (manual == 0U)
        {
            QR_SetMode(QR_MODE_COMMAND);        /* 自动 -> 手动 */
            manual         = 1U;
            s_qr_trig_wait = 1U;
            s_qr_trig_tick = Tick_Get();
            USART1_SendTxt("MANUAL");
        }
        else
        {
            QR_TriggerOnce();                   /* 手动模式扫一次 */
            USART1_SendTxt("SCAN");
        }
    }
    else if (stage == 2U)
    {
        QR_SetMode(QR_MODE_AUTO);               /* 长按 3s 回自动 */
        s_qr_manual_done = 0U;
        manual         = 0U;
        s_qr_trig_wait = 0U;
        USART1_SendTxt("AUTO");
    }
}


/*============================ 动作表执行 ============================*/
/* actions[] 在 main() 里，格式 { 动作类型, 数值 }：
 *   舵机数值是目标角度（度），步进数值是圈数（负值=反转）。
 * 现在由 Grab_Task() 分段执行；旧的 K1 单步路径（KeySeq_Task）保留，
 * 但不在 NAV 主流程里。增删动作时要同步改 Grab_Task 里的分段下标。
 */
typedef enum
{
    ACT_SERVO1 = 0,     /* 1 号舵机 -> value 度 */
    ACT_SERVO2,         /* 2 号舵机 -> value 度（绝对） */
    ACT_SERVO2_REL,     /* 2 号舵机 -> 在当前角度基础上增加 value 度 */
    ACT_SERVO3,         /* 3 号舵机 -> value 度 */
    ACT_STEPPER1,       /* 步进电机 1 -> value 圈 */
    ACT_STEPPER2        /* 步进电机 2 -> value 圈 */
} SeqActionKind_t;

typedef struct
{
    u8    kind;         /* SeqActionKind_t */
    float value;        /* 舵机角度或步进圈数 */
} SeqAction_t;

/* 上电初始角和步进速度；动作内容在 main() 的 actions[] 里 */
typedef struct
{
    u32   step_freq_hz;      /* 步进速度，Hz */
    float servo1_init_deg;   /* 上电：1号初始角（GRAB_SERVO1_INIT_DEG） */
    float servo2_init_deg;   /* 上电：2号初始角（GRAB_SERVO2_INIT_DEG） */
    float servo3_init_deg;   /* 上电：3号初始角（GRAB_SERVO3_INIT_DEG） */
} SeqParams_t;

static u8 s_seq_step = 0U;     /* 当前执行到 actions[] 的第几步 */
static u8 s_seq_pass = 0U;     /* 当前是第几轮，0 开始 */
static u8 s_seq_done = 0U;     /* 1 = 3 轮已跑完，K1 不再动作 */
static float s_servo2_deg = 0.0f;      /* 2 号当前指令角，用于相对动作 */
static u8 s_servo2_deg_valid = 0U;     /* 1 = s_servo2_deg 已初始化 */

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
            Servo_SetAngle(SERVO_2, a->value);
            s_servo2_deg = Servo_GetAngle(SERVO_2);
            s_servo2_deg_valid = 1U;
            break;

        case ACT_SERVO2_REL:
            if (s_servo2_deg_valid == 0U)
            {
                s_servo2_deg = p->servo2_init_deg;
                s_servo2_deg_valid = 1U;
            }
            Servo_SetAngle(SERVO_2, s_servo2_deg + a->value);
            s_servo2_deg = Servo_GetAngle(SERVO_2);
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
            (void)Stepper_TurnRevs(STEPPER_AXIS_1, a->value, GRAB_STEP1_FREQ_HZ, 0);
            break;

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
static u8 KeySeq_Task(const SeqParams_t *p,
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

            if ((kind == ACT_SERVO1) || (kind == ACT_SERVO2) ||
                (kind == ACT_SERVO2_REL) || (kind == ACT_SERVO3))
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
   3) 对好位后自动执行第 3~13 条，然后发 "001_OK"
   4) 等摄像头切到第 2 个目标，执行第 14~24 条，发 "002_OK"
   5) 等第 3 个目标，执行第 25~36 条，结束
   抓取期间 K1 由主循环处理，按一下立刻停车退出。 */

#define GRAB_STILL_PX          4       /* 坐标变化小于它算“没动”（像素） */
#define GRAB_STILL_MS          300U    /* 连续这么久、且期间有新的摄像头帧，没动 = 物料停稳；转盘是移动一会停一会，只能按静止物料纠正 */
#define GRAB_STILL_FAST_MS     100U    /* 已经确认停过一次后，后续每步只要 100ms 没动就够；转盘重新转会被 4px 变化判出来 */
#define GRAB_ALIGN_DEADBAND    3       /* 对准死区（像素）：水平和垂直偏差都 ≤3 才算对准 */
#define GRAB_ALIGN_MM_PER_PX   0.45f   /* 1 像素约多少毫米：决定每步走多远，实车可微调 */
#define GRAB_ALIGN_MAX_STEP_MM 100      /* 单次修正最大步长 mm */
#define GRAB_ALIGN_MIN_STEP_MM 2       /* 单次修正最小步长 mm */
#define GRAB_ALIGN_SPEED       220     /* 修正时的速度 mm/s（慢一点更准） */
#define GRAB_ALIGN_SPEED_MIN   70      /* 小步长时的速度：步子越小走得越慢，别一窜一窜 */
#define GRAB_ALIGN_START_STILL_MS 150U  /* 对齐开始只需确认 150ms 没动，之后每步只查最新一帧 */
#define GRAB_ALIGN_STRAFE_PCT  70      /* 横移（画面 y，偏上/偏下）步长和速度缩放：太小会慢，太大会冲过头 */
#define GRAB_ALIGN_YAW_TOL_DEG 1.2f    /* 对位期间车头偏离超过它就先转回原角度 */
#define GRAB_ALIGN_YAW_MAX_DEG 5.0f    /* 单次回正最大角度 */
#define GRAB_ALIGN_YAW_SPEED   100     /* 回正转速 mm/s（原地转） */
#define GRAB_ARM_SETTLE_MS     400U    /* 舵机动作完再等这么久，机械臂彻底到位才允许对位 */
#define GRAB_ALIGN_MAX_MOVES   10U     /* 最多修正这么多次，防止方向接反越走越远 */
#define GRAB_ALIGN_LOST_TOL    30      /* 丢目标时，最后一次误差小于它就算对准 */
#define GRAB_ALIGN_LOST_MS     1500U   /* 丢目标超过这么久：不再等，直接抓 */
#define GRAB_LOST_GRAB_ENABLE   0       /* 1 = 丢目标超时后按最后坐标盲抓（原逻辑）；0 = 一直等目标回来 */
#define GRAB_ARRIVE_TOL_PX     12      /* 水平方向回到对位记录点，±12 像素以内、停稳才开抓 */
#define GRAB_ARRIVE_TOL_Y_PX    8       /* 垂直方向回到对位记录点，±8 像素以内、停稳才开抓 */
#define GRAB_ARRIVE_TOL_SOFT_PX   35   /* 宽松抓取窗口：紧窗口进不去时用 */
#define GRAB_ARRIVE_TOL_SOFT_Y_PX 28
#define GRAB_SOFT_GRAB_MS         700U /* 在宽松窗口稳定这么久还进不去紧窗口，就按宽松的抓 */
#define GRAB_GRAB_STILL_PX     12       /* 抓取前停稳判断的抖动容差，识别框本身会跳几个像素 */
/* 1 = 对位完成后直接抓第一段，不再等 GO / T / 记录点（和 2-5 物料抓取一样）。
   0 = 原来的流程：发 GO，等摄像头回 T，再等物料回到记录点。 */
#define GRAB_FIRST_DIRECT       0

/* 1 = 抓取前还要物料连续 100ms 坐标变化不超过 GRAB_STILL_PX 才允许抓；
   0 = 坐标进窗口就抓。物块是静止的，用 1 防止移动/误识别直接触发。 */
#define GRAB_AT_REF_STILL       1

/* ---------- 粗加工区放置对位：三个带数字的圆（左=1，中=2，右=3） ---------- */
#define PLACE_TARGET_X          325     /* 圆环对位目标 x（画面中心） */
#define PLACE_TARGET_Y          229     /* 圆环对位目标 y */
#define PLACE_TOL_PX            1       /* x/y 对准允许误差，±1 像素内算到位 */
#define PLACE_TILT_TOL_DEG      1.2f    /* 三圆连线水平角容差，放宽避免一直转 */
#define PLACE_MM_PER_PX         0.30f   /* 像素 -> 毫米，先保守，避免一次走过头 */
#define PLACE_MM_PER_PX_X       0.50f   /* 水平方向（x）单独给大一点，纠正更灵敏 */
#define PLACE_STEP_MAX_MM_X     30      /* 水平方向单次最大步长 mm */
#define PLACE_STEP_MAX_MM       20      /* 单次平移最大步长 mm，限制过冲 */
#define PLACE_STEP_MIN_MM       2       /* 单次平移最小步长 mm */
#define PLACE_SPEED             100     /* 平移速度 mm/s */
#define PLACE_SPEED_MIN         50      /* 小步时最低速度 mm/s */
#define PLACE_TURN_GAIN         1.0f    /* 图像倾角 -> 车转角度的增益 */
#define PLACE_TURN_MAX_DEG      10.0f   /* 单次最大转角 */
#define PLACE_TURN_MIN_DEG      0.3f    /* 单次最小转角 */
#define PLACE_TURN_SPEED        110     /* 原地转速度（慢点，别转过头） */
#define PLACE_MAX_MOVES         500U    /* 连续纠正直到对准：上限只防跑飞 */
#define PLACE_WAIT_TIMEOUT_MS   30000U  /* 凑不齐三个圆/摄像头重启：等它恢复，别急着退出对位 */
#define PLACE_STILL_PX          5       /* 圆坐标变化小于它算“没动”（像素） */
#define PLACE_STILL_MS          250U    /* 连续 250ms 不动才认为停稳 */
#define PLACE_TOTAL_TIMEOUT_MS  180000U /* 连续纠正直到对准：总超时只防跑飞 */
#define PLACE_ALIGN_FALLBACK_MS 12000U  /* 对位超过 12 秒仍未完成：中间圆环有效就直接进入放置，避免卡死不动作 */
#define PLACE_SERVO_GAP_FAST_MS 450U    /* 3号舵机只转 40~50 度，450ms 就到位 */
#define PLACE_SERVO_GAP_MS      700U    /* 放置动作每个舵机后等它到位（ms），2号舵机要转180° */
#define PLACE_TURN_DIR_INIT     (-1)    /* 倾角为正时先按这个方向转，反了自动翻 */
#define PLACE_Y_DIR_INIT        (-1)    /* 上下（画面 y）纠正方向：实车反了就改这里 */
#define PLACE_SERVO2_FIRST_DEG  17.0f   /* 第 2/3 个放置的基准：17° */
#define PLACE_SERVO2_STEP_DEG   90.0f   /* 之后每后一个 +90° */ 
#define PLACE_SERVO2_START_DEG  13.0f   /* 第一个放置的：2号舵机 13°（原来 17°） */
/* 第 idx 个圆环对应的 2 号舵机角度：idx=0 用 15°，之后仍是 17+90*idx（107、197） */
#define PLACE_SERVO2_DEG(idx) \
    (((idx) == 0U) ? PLACE_SERVO2_START_DEG : \
     (PLACE_SERVO2_FIRST_DEG + PLACE_SERVO2_STEP_DEG * (float)(idx)))
/* 默认顺序 2 -> 3 -> 1；第一轮用二维码第 2 组、第二轮用第 4 组覆盖 */
static const u8 s_place_order_default[3] = { 2U, 3U, 1U };
static u8 s_place_order[3] = { 2U, 3U, 1U };  /* 由二维码第 2/4 组覆盖 */
#define PLACE_ORDER_COUNT  3U
#define GRAB_RETURN_SPEED      180     /* 抓取转回原角度速度 mm/s */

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
#define GRAB_RETURN_TOL_DEG    0.5f    /* 偏差小于它就不转（度） */
/* 回正最多只纠这么多度。抓取原地静止十几秒，IMU 的 yaw 会漂，
   回正如果照着漂出来的差值去转，会把车真的拧歪（每天漂的方向还不一样）。
   偏差小说明车确实被碰歪了，纠回来；偏差大几乎都是 yaw 漂，不动车。 */
#define GRAB_RETURN_MAX_DEG    2.0f

/* 抓完要不要"回正"。
   回正是按抓取前记下的绝对 yaw 转回去的，但抓取原地静止十几秒，
   这期间 IMU 的 yaw 会漂：车没动、读数变了，回正就真把车拧一个角度。
   之后导航重新锚定，把被拧过的车头当成 0 度，后面的 90 度转弯和直行
   就全都跟着偏，而且每次漂多少不一样，转出来忽多忽少。
   抓取对位全程在锁车头（s_align_yaw），不回正也不会跑偏，所以默认关。 */
#define GRAB_RETURN_ENABLE      1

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

static u8  s_place_started;    /* 0 = 刚到放置点，还没初始化 */
static u8  s_ring_mode;        /* 1 = 已让摄像头进入找圆模式（只在粗加工区用） */
static u32 s_ring_tick;        /* RING 心跳重发计时：摄像头重启后能自动恢复找圆 */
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
static float s_place_servo2_deg = PLACE_SERVO2_FIRST_DEG; /* 当前放置顺序对应的2号舵机第二步角度 */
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
static u8  s_place_seq_idx;    /* 0..2 = 放置，3..5 = 回收 */
static u8  s_place_round;      /* 0 = 第一轮放置，1 = 第二轮放置 */
static u8  s_place_skip_recover; /* 1 = 只放不收（暂存区） */
static float s_place_yaw;          /* 对位完成时的车头角度 */
static u8  s_place_yaw_ok;         /* 1 = 角度已经记录 */
static u8  s_place_tb_started;     /* 1 = 回正动作已经启动 */
static u8  s_place_turning_back;   /* 1 = 机械臂做完，正在把车头转回去 */
static u32 s_place_act_tick;   /* 舵机动作开始时刻 */
static u32 s_place_servo_gap_ms = PLACE_SERVO_GAP_MS;  /* 本次舵机动作等多久 */
static s32 s_align_prev_err;    /* 上一次修正前的误差 */
static u8  s_align_have_prev;   /* 1 = 有上一次误差记录 */
static u8  s_align_started;    /* 0 = 刚进对位，要先给摄像头发 ALL */
static u32 s_align_tick;       /* 发完 ALL 的等待计时 */
static u32 s_align_all_tick;   /* ALL 重发计时，防丢 */
static u32 s_arm_settle_tick;  /* 舵机动作完的稳定计时 */
static float s_align_yaw;      /* 对位开始时记下的车头方向：整个过程不转向 */
static float s_grab_yaw;          /* 抓取前记下的车头角度 */
static u8    s_grab_yaw_ok;       /* 1 = 记下的角度有效 */
static u8    s_grab_return_enable = GRAB_RETURN_ENABLE;  /* 回正开关（变量形式，避免编译器的不可达警告） */
static u8    s_turn_back_started; /* 1 = 已经发了转回原角度的动作 */
static u8    s_switch_armed;      /* 1 = 已收到 T，正在等下一个物块进画面 */
static u32   s_switch_cmd_tick;  /* 001_OK/002_OK 重发计时，防丢 */
static u32   s_switch_frames;     /* 收到 T 时已经收到的坐标行数 */

/*============================ 抓取/放置时锁轮 ============================*/
/* 机械臂加速/急停时，整车会被惯性带得转一点。原来停车只调 Mecanum_Stop()，
   而 MOTOR_STOP_SHORT_BRAKE = 0 时那是把电机悬空（滑行），静止时没有任何保持力，
   所以车会被机械臂带歪。
   这里用编码器做位置伺服：位置误差 -> 目标轮速 -> 轮速 PI -> PWM。轮速环直接沿用
   CarPID 里调好的那套参数（前馈 0.42、KP 0.55、KI 1.10、速度低通 0.65、10ms 周期），
   相当于把四个轮子当步进电机一样锁在原来的位置。
   只在机械臂动作期间生效（看门狗式的状态判断在 Grab_Task / Place_Task 里）。 */
#define HOLD_POS_KP            2.0f     /* 位置误差(mm) -> 目标轮速(mm/s)，太大容易来回摆 */
#define HOLD_V_MAX             80.0f    /* 目标轮速上限 mm/s */
#define HOLD_ERR_DEAD_MM       0.30f    /* 位置误差死区（约 1.5 个编码器计数），避免原地抖 */
#define HOLD_WHEEL_KP          0.55f    /* 轮速环：和 CarPID 保持一致 */
#define HOLD_WHEEL_KI          1.10f
#define HOLD_WHEEL_I_LIMIT     220.0f
#define HOLD_WHEEL_FF          0.42f
#define HOLD_SPEED_LPF         0.65f
#define HOLD_PERIOD_MS         10U      /* 控制周期，和 CarPID 一样 */

static s32   s_hold_cnt[MOTOR_COUNT];   /* 锁轮目标：四个轮子的编码器计数 */
static s32   s_hold_last[MOTOR_COUNT];  /* 上次采样的计数 */
static float s_hold_vf[MOTOR_COUNT];    /* 滤波后的轮速（mm/s） */
static float s_hold_i[MOTOR_COUNT];     /* 轮速环积分（mm/s·s） */
static u8    s_hold_init[MOTOR_COUNT];  /* 1 = 该轮速度滤波已初始化 */
static u32   s_hold_tick;               /* 上一次控制时刻 */
static u8    s_hold_on;                 /* 1 = 锁轮中 */

/* 放开锁轮：车要开始主动运动了（或者动作结束），下次静止时重新记目标 */
static void Hold_Release(void)
{
    s_hold_on = 0U;
}

/* 把当前位置记成锁轮目标 */
static void Hold_Capture(void)
{
    u8 i;

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        s_hold_cnt[i]  = WheelEncoder_GetCount((MotorId_t)i);
        s_hold_last[i] = s_hold_cnt[i];
        s_hold_vf[i]   = 0.0f;
        s_hold_i[i]    = 0.0f;
        s_hold_init[i] = 0U;
    }

    s_hold_tick = Tick_Get();
    s_hold_on   = 1U;
}

/* 每圈调一次：10ms 周期，位置误差 -> 目标轮速 -> 轮速 PI -> PWM */
static void Hold_Task(void)
{
    u8    i;
    u32   dt_ms;
    float dt;
    s32   cnt;
    float raw;
    float err_mm;
    float v_target;
    float e;
    float i_new;
    float i_term;
    float out;

    if (s_hold_on == 0U)
    {
        Hold_Capture();
        return;
    }

    dt_ms = Tick_Elapsed(s_hold_tick);
    if (dt_ms < HOLD_PERIOD_MS)
    {
        return;                     /* 还没到控制周期 */
    }
    s_hold_tick = Tick_Get();
    dt = (float)dt_ms / 1000.0f;

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        cnt = WheelEncoder_GetCount((MotorId_t)i);

        /* 轮速：计数差 -> mm/s，再做低通 */
        raw = ((float)(cnt - s_hold_last[i])) *
              (WHEEL_CIRCUM_MM / ENCODER_COUNTS_PER_REV) / dt;
        s_hold_last[i] = cnt;

        if (s_hold_init[i] == 0U)
        {
            s_hold_vf[i]   = raw;
            s_hold_init[i] = 1U;
        }
        else
        {
            s_hold_vf[i] += HOLD_SPEED_LPF * (raw - s_hold_vf[i]);
        }

        /* 位置误差 -> 目标轮速（误差小就停，别为编码器噪声出力） */
        err_mm = ((float)(s_hold_cnt[i] - cnt)) *
                 (WHEEL_CIRCUM_MM / ENCODER_COUNTS_PER_REV);

        if ((err_mm < HOLD_ERR_DEAD_MM) && (err_mm > -HOLD_ERR_DEAD_MM))
        {
            v_target = 0.0f;
        }
        else
        {
            v_target = HOLD_POS_KP * err_mm;
            if (v_target > HOLD_V_MAX)  { v_target = HOLD_V_MAX; }
            if (v_target < -HOLD_V_MAX) { v_target = -HOLD_V_MAX; }
        }

        /* 轮速 PI + 前馈，参数和 CarPID 里的一致 */
        e      = v_target - s_hold_vf[i];
        i_new  = s_hold_i[i] + e * dt;
        i_term = HOLD_WHEEL_KI * i_new;

        if (i_term > HOLD_WHEEL_I_LIMIT)
        {
            i_term =  HOLD_WHEEL_I_LIMIT;
            i_new  =  HOLD_WHEEL_I_LIMIT / HOLD_WHEEL_KI;
        }
        else if (i_term < -HOLD_WHEEL_I_LIMIT)
        {
            i_term = -HOLD_WHEEL_I_LIMIT;
            i_new  = -HOLD_WHEEL_I_LIMIT / HOLD_WHEEL_KI;
        }
        s_hold_i[i] = i_new;

        out = HOLD_WHEEL_FF * v_target + HOLD_WHEEL_KP * e + i_term;

        if (out > (float)MOTOR_SPEED_MAX)  { out = (float)MOTOR_SPEED_MAX; }
        if (out < -(float)MOTOR_SPEED_MAX) { out = -(float)MOTOR_SPEED_MAX; }

        Motor_SetSpeed((MotorId_t)i, (s16)out);
    }
}

/* 抓取/放置任务每圈调一次：CarPID 没在动就锁轮，在动就放开 */
static void Hold_Service(void)
{
    if (CarPID_GetState() != CARPID_RUNNING)
    {
        Hold_Task();
    }
    else
    {
        Hold_Release();
    }
}


static void Grab_Reset(void)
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
    s_align_have_prev = 0U;
    s_arm_settle_tick = 0U;
    s_grab_yaw        = 0.0f;
    s_grab_yaw_ok     = 0U;
    s_switch_armed      = 0U;
    s_switch_frames     = 0U;
    s_switch_cmd_tick   = 0U;
    s_turn_back_started = 0U;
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
    float yaw_err;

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

    /* 第一步前按 GRAB_ALIGN_START_STILL_MS 确认转盘停住；
       之后每次挪完车只查最新一帧有没有超过 4 像素的跳动，
       转盘一旦重新转起来一帧就会跳 8~10 像素，直接被挡回去。 */
    if (Grab_StillMs(x, y, (s_align_moves == 0U) ? GRAB_ALIGN_START_STILL_MS : 0U) == 0U)
    {
        return 0U;                  /* 物料还在动，等它停 */
    }

    s_align_last_x = x;
    s_align_last_y = y;

    ex = (s32)x - (s32)VISION_TARGET_X;
    ey = (s32)y - (s32)VISION_TARGET_Y;

    err = Demo_Abs(ex);
    if (Demo_Abs(ey) > err)
    {
        err = Demo_Abs(ey);
    }

    s_align_have_last = 1U;
    s_align_last_err  = err;
    s_align_last_tick = Tick_Get();

    if (err <= GRAB_ALIGN_DEADBAND)
    {
        Grab_RefSet(x, y);          /* 对准点就是之后的抓取触发点 */
        return 1U;                  /* 对准了 */
    }

    if (s_align_moves >= GRAB_ALIGN_MAX_MOVES)
    {
        Grab_RefSet(x, y);
        return 1U;                  /* 修正太多次，先干活，防止方向接反一直走 */
    }
    s_align_moves++;

    /* 横移/直行时轮子打滑会把车头一点点带歪，几轮下来角度就不固定了。
       偏得多就先原地转回对位开始时记下的角度，保证全程车头不变 */
    if (CarPID_YawReady() != 0U)
    {
        yaw_err = s_align_yaw - CarPID_GetYaw();
        while (yaw_err > 180.0f)  { yaw_err -= 360.0f; }
        while (yaw_err < -180.0f) { yaw_err += 360.0f; }

        if ((yaw_err > GRAB_ALIGN_YAW_TOL_DEG) ||
            (yaw_err < -GRAB_ALIGN_YAW_TOL_DEG))
        {
            if (yaw_err > GRAB_ALIGN_YAW_MAX_DEG)
            {
                yaw_err = GRAB_ALIGN_YAW_MAX_DEG;
            }
            if (yaw_err < -GRAB_ALIGN_YAW_MAX_DEG)
            {
                yaw_err = -GRAB_ALIGN_YAW_MAX_DEG;
            }
            (void)CarPID_TurnAngle(yaw_err, GRAB_ALIGN_YAW_SPEED);
            s_still_init = 0U;
            return 0U;
        }
    }

    /* 误差没变小（步子迈大了 / 过冲），增益减半 */
    if ((s_align_have_prev != 0U) && (err >= s_align_prev_err))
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

    if (Demo_Abs(ey) >= Demo_Abs(ex))
    {
        /* 偏上 -> 向右（正），偏下 -> 向左（负） */
        CarPID_SetNextYawTarget(s_align_yaw);   /* 方向不变，只平移 */
        (void)CarPID_StrafeDistance((ey < 0) ? step : -step, spd);
    }
    else
    {
        /* 偏左 -> 后退（负），偏右 -> 前进（正） */
        CarPID_SetNextYawTarget(s_align_yaw);   /* 方向不变，只平移 */
        (void)CarPID_DriveDistance((ex < 0) ? -step : step, spd);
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

    s_grab_dbg_state = 0U;

    if (MaixCAM_HasTarget() == 0U)
    {
        s_still_init  = 0U;
        s_soft_active = 0U;
        return 0U;
    }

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
        return 0U;
    }

#if GRAB_AT_REF_STILL
    still_ok = Grab_Still(x, y);
#else
    still_ok = 1U;
#endif

    if ((in_tight != 0U) && (still_ok != 0U))
    {
        s_soft_active    = 0U;
        s_grab_dbg_state = 3U;
        return 1U;                  /* 紧窗口内且停稳：直接抓 */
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



/* 执行一条动作：步进要等转完，舵机要等 VISION_SERVO_GAP_MS */
static void Grab_DoAction(const SeqParams_t *p, const SeqAction_t *a)
{
    u8    kind;
    float prev3;

    prev3 = Servo_GetAngle(SERVO_3);   /* 动作前的角度，用来按转角给等待时间 */
    kind  = a->kind;
    KeySeq_DoAction(p, a);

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
        return (Stepper_IsBusy(STEPPER_AXIS_1) != 0U) ? 1U : 0U;
    }
    if (s_grab_axis == 2U)
    {
        return (Stepper_IsBusy(STEPPER_AXIS_2) != 0U) ? 1U : 0U;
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
static u8 Grab_Task(const SeqParams_t *p, const SeqAction_t *a, u8 count)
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
            if (count < 38U)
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
                s_grab_end        = 14U;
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
                    s_grab_end   = 14U;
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
                s_align_yaw       = CarPID_GetYaw();   /* 锁住车头方向，对位只平移 */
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
                s_grab_end      = 14U;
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
                        s_grab_idx = 15U;
                        s_grab_end = 25U;
                    }
                    else if (s_grab_seg == 1U)
                    {
                        s_grab_seg = 2U;
                        s_grab_idx = 26U;
                        s_grab_end = 37U;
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
                s_switch_armed  = 1U;
                s_switch_frames = MaixCAM_FrameCount();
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
                s_grab_end = 14U;
            }
            else if (s_grab_seg == 1U)
            {
                s_grab_idx = 15U;
                s_grab_end = 25U;
            }
            else
            {
                s_grab_idx = 26U;
                s_grab_end = 37U;
            }

            s_still_init    = 0U;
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


/* 抓取过程调试：NAV 模式下覆盖 OLED 第 4 行，只显示、不影响抓取逻辑。
   G:SET1/SET2/ARM/ALGN/WAIT/RUN/TURN/DONE = 抓取状态；
   C:NO = 摄像头掉线，C:0 = 在线但没目标，C:Y = 有目标；
   Axx = 本轮对位已经修正了几次。 */
static void Grab_ShowDebug(void)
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
}


/*============================ 粗加工区放置对位 ============================*/
/* 在粗加工区停车后调用：摄像头发三个圆的【框中心】，三点连成一条水平线。
   1) 这条线偏离水平的角度 -> 转车
   2) 中间圆环 y 误差 -> 左右横移（CarPID_StrafeDistance）
   3) 中间圆环 x 误差 -> 前后移动（CarPID_DriveDistance）
   对位完成后按 s_place_order[] 依次执行放置表和回收表。
   返回 1 = 放置+回收完成，或超时/动作次数上限结束 */
static void Place_Reset(void)
{
    Hold_Release();

    s_place_started    = 0U;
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
    s_place_servo2_deg = PLACE_SERVO2_START_DEG;
    s_place_last_step  = 0;
    s_place_last_turn  = 0.0f;
    s_place_still_init = 0U;
    s_place_still_tick = 0U;
    s_place_phase      = 0U;
    s_place_act_idx    = 0U;
    s_place_act_busy   = 0U;
    s_place_seq_idx = 0U;
    s_place_act_axis   = 0U;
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
   第 1~4 条在抓取前执行；第 5~15、16~26、27~38 条分三段执行。 */
static SeqAction_t actions[] =
{
    { ACT_STEPPER1, +2.0f },   /* 第 1 条：步进电机 1 正转 2.0 圈（初始化，只跑一次） */
    { ACT_STEPPER2, +1.2f },   /* 第 2 条：步进电机 2 正转 1.2 圈（抓取前，先于 1 号舵机） */
    { ACT_SERVO3,   100.0f },   /* 第 3 条：3 号舵机 -> 100°（抓取前，先于 1 号舵机） */
    { ACT_SERVO1,   70.0f },   /* 第 4 条：1 号舵机 -> 70° */
    { ACT_STEPPER1, -1.0f },   /* 第 5 条：步进电机 1 反转 1.0 圈（视觉到位后自动跑 5～15） */
    { ACT_SERVO3,   0.0f },    /* 第 6 条：3 号舵机 -> 0°（跟随第 5 条自动执行） */
    { ACT_STEPPER1, +1.0f },   /* 第 7 条：电机 1 回升到下降前（抵消第 5 条） */
    { ACT_SERVO1,   242.0f },  /* 第 8 条：1 号舵机 -> 242° */
    { ACT_STEPPER2, -1.4f },   /* 第 9 条：步进电机 2 反转 1.4 圈 */
    { ACT_STEPPER1, -1.0f },   /* 第 10 条：步进电机 1 反转 1.0 圈 */
    { ACT_SERVO3,   50.0f },   /* 第 11 条：3 号舵机 -> 50° */
    { ACT_STEPPER1, +1.0f },   /* 第 12 条：电机 1 回升到第 10 条下降前 */
    { ACT_STEPPER2, +1.4f },   /* 第 13 条：电机 2 回到原来的角度（抵消第 9 条的 -1.4） */
    { ACT_SERVO1,   70.0f },   /* 第 14 条：1 号舵机 -> 70° */
    { ACT_SERVO2_REL, +90.0f },/* 第 15 条：2 号舵机 +90°（跑完发 001_OK，等第 2 个目标） */
    { ACT_STEPPER1, -1.0f },   /* 第 16 条：步进电机 1 反转 1.0 圈 */
    { ACT_SERVO3,   0.0f },    /* 第 17 条：3 号舵机 -> 0° */
    { ACT_STEPPER1, +1.0f },   /* 第 18 条：电机 1 回升 +1.0 圈（抵消第 16 条） */
    { ACT_SERVO1,   242.0f },  /* 第 19 条：1 号舵机 -> 242° */
    { ACT_STEPPER2, -1.5f },   /* 第 20 条：步进电机 2 反转 1.5 圈 */
    { ACT_STEPPER1, -1.0f },   /* 第 21 条：步进电机 1 反转 1.0 圈 */
    { ACT_SERVO3,   50.0f },   /* 第 22 条：3 号舵机 -> 50° */
    { ACT_STEPPER1, +1.0f },   /* 第 23 条：电机 1 回升到第 21 条下降前 */
    { ACT_STEPPER2, +1.5f },   /* 第 24 条：电机 2 回到原来的角度 */
    { ACT_SERVO1,   70.0f },   /* 第 25 条：1 号舵机 -> 70° */
    { ACT_SERVO2_REL, +90.0f },/* 第 26 条：2 号舵机 +90°（跑完发 002_OK，等第 3 个目标） */
    { ACT_STEPPER1, -1.0f },   /* 第 27 条：步进电机 1 反转 1.0 圈（第 3 个目标到位后） */
    { ACT_SERVO3,   0.0f },    /* 第 28 条：3 号舵机 -> 0°（之后重复第 7～14 条） */
    { ACT_STEPPER1, +1.0f },   /* 第 29 条：电机 1 回升（同第 7 条） */
    { ACT_SERVO1,   242.0f },  /* 第 30 条：1 号舵机 -> 242°（同第 8 条） */
    { ACT_STEPPER2, -1.5f },   /* 第 31 条：步进电机 2 反转 1.5 圈 */
    { ACT_STEPPER1, -1.0f },   /* 第 32 条：步进电机 1 反转 1.0 圈（同第 10 条） */
    { ACT_SERVO3,   50.0f },   /* 第 33 条：3 号舵机 -> 50°（同第 11 条） */
    { ACT_STEPPER1, +1.0f },   /* 第 34 条：电机 1 回升（同第 12 条） */
    { ACT_STEPPER2, +1.5f },   /* 第 35 条：电机 2 回到原来的角度 */
    { ACT_SERVO1,   70.0f },   /* 第 36 条：1 号舵机 -> 70°（同第 14 条，最后一条） */
    { ACT_STEPPER2, -2.0f },   /* 第 37 条：步进电机 2 反转 2.0 圈（抓完收回） */
    { ACT_SERVO3,   70.0f },   /* 第 38 条：3 号舵机 -> 70°（搬运姿态） */
    /* 下面继续加，例如：
       { ACT_SERVO2,   45.0f },
       { ACT_STEPPER2, -1.5f }, */
};

/* 圆环2的放置动作；执行顺序由 s_place_order[] 决定 */
static const SeqAction_t s_place_ring2_actions[] =
{
    { ACT_SERVO3,   40.0f },                /* 1. 3号舵机 -> 40° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机：运行时按放置顺序覆盖 */
    { ACT_SERVO1,   239.0f },               /* 3. 1号舵机 -> 239° */
    { ACT_STEPPER1, -1.1f },                /* 4. 步进1 -1.1 圈 */
    { ACT_SERVO3,   0.0f },                 /* 5. 3号舵机 -> 0° */
    { ACT_STEPPER1, 1.1f },                 /* 6. 步进1 +1.1 圈 */
    { ACT_SERVO1,   72.0f },                /* 7. 1号舵机 -> 72° */
    { ACT_STEPPER1, -3.28f },                /* 8. 步进1 -3.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 9. 3号舵机 -> 40° */
    { ACT_STEPPER1, 3.28f },                 /* 10. 步进1 +3.28 圈 */
};
#define PLACE_RING2_ACTION_COUNT  ((u8)(sizeof(s_place_ring2_actions) / sizeof(s_place_ring2_actions[0])))

/* 圆环1的放置动作（当前顺序：圆环3之后） */
static const SeqAction_t s_place_ring1_actions[] =
{
    { ACT_SERVO3,   40.0f },                /* 1. 3号舵机 -> 40° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机：运行时按放置顺序覆盖 */
    { ACT_SERVO1,   242.0f },               /* 3. 1号舵机 -> 242° */
    { ACT_STEPPER1, -1.1f },                /* 4. 步进1 -1.1 圈 */
    { ACT_SERVO3,   0.0f },                 /* 5. 3号舵机 -> 0° */
    { ACT_STEPPER1, 1.1f },                 /* 6. 步进1 +1.1 圈 */
    { ACT_SERVO1,   119.0f },                /* 7. 1号舵机 -> 119° */
    { ACT_STEPPER2, 1.1f },                 /* 8. 步进2 +1.1 圈 */
    { ACT_STEPPER1, -3.28f },               /* 9. 步进1 -3.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 10. 3号舵机 -> 40° */
    { ACT_STEPPER1, 3.28f },                /* 11. 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.1f },                /* 12. 步进2 -1.1 圈 */
};
#define PLACE_RING1_ACTION_COUNT  ((u8)(sizeof(s_place_ring1_actions) / sizeof(s_place_ring1_actions[0])))

/* 圆环3的放置动作（当前顺序：圆环2之后） */
static const SeqAction_t s_place_ring3_actions[] =
{
    { ACT_SERVO3,   40.0f },                /* 1. 3号舵机 -> 40° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机：运行时按放置顺序覆盖 */
    { ACT_SERVO1,   240.0f },               /* 3. 1号舵机 -> 240° */
    { ACT_STEPPER1, -1.1f },                /* 4. 步进1 -1.1 圈 */
    { ACT_SERVO3,   -10.0f },                 /* 5. 3号舵机 -> -10° */
    { ACT_STEPPER1, 1.1f },                 /* 6. 步进1 +1.1 圈 */
    { ACT_SERVO1,   30.0f },               /* 7. 1号舵机 -> 30° */
    { ACT_STEPPER2, 1.9f },                 /* 8. 步进2 +1.9 圈 */
    { ACT_STEPPER1, -3.28f },               /* 9. 步进1 -3.28 圈 */
    { ACT_SERVO3,   40.0f },                /* 10. 3号舵机 -> 40° */
    { ACT_STEPPER1, 3.28f },                /* 11. 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.9f },                /* 12. 步进2 -1.9 圈 */
};

#define PLACE_RING3_ACTION_COUNT  ((u8)(sizeof(s_place_ring3_actions) / sizeof(s_place_ring3_actions[0])))

/* 圆环2的回收动作；2号舵机角度由 s_place_order[] 中的位置覆盖 */
static const SeqAction_t s_place_recover_ring2_actions[] =
{
    { ACT_SERVO1,   72.0f },                /* 1. 1号舵机 -> 72° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机 -> 17°（按顺序覆盖） */
    { ACT_STEPPER1, -3.28f },               /* 3. 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 4. 3号舵机 -> 0° */
    { ACT_STEPPER1, 3.28f },                /* 5. 步进1 +3.28 圈 */
    { ACT_SERVO1,   242.0f },               /* 6. 1号舵机 -> 242° */
    { ACT_STEPPER1, -1.1f },                /* 7. 步进1 -1.1 圈 */
    { ACT_SERVO3,   40.0f },                /* 8. 3号舵机 -> 40° */
    { ACT_STEPPER1, 1.1f },                 /* 9. 步进1 +1.1 圈 */
//   { ACT_SERVO1,   70.0f },                /* 10. 1号舵机 -> 70° */
};
#define PLACE_RECOVER_RING2_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring2_actions) / sizeof(s_place_recover_ring2_actions[0])))

/* 圆环1的回收动作；2号舵机在放置角度基础上 */
static const SeqAction_t s_place_recover_ring1_actions[] =
{
    { ACT_SERVO1,   119.0f },                /* 1. 1号舵机 -> 119° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机 -> 上一次角度 +90°（按顺序覆盖） */
    { ACT_STEPPER2, 1.1f },                 /* 3. 步进2 +1.1 圈 */
    { ACT_STEPPER1, -3.28f },               /* 4. 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 5. 3号舵机 -> 0° */
    { ACT_STEPPER1, 3.28f },                /* 6. 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.1f },                /* 7. 步进2 -1.1 圈 */
    { ACT_SERVO1,   242.0f },               /* 8. 1号舵机 -> 242° */
    { ACT_STEPPER1, -1.1f },                /* 9. 步进1 -1.1 圈 */
    { ACT_SERVO3,   40.0f },                /* 10. 3号舵机 -> 40° */
    { ACT_STEPPER1, 1.1f },                 /* 11. 步进1 +1.1 圈 */
//    { ACT_SERVO1,   70.0f },                /* 12. 1号舵机 -> 70° */
};
#define PLACE_RECOVER_RING1_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring1_actions) / sizeof(s_place_recover_ring1_actions[0])))

/* 圆环3的回收动作；2号舵机在放置角度基础上 */
static const SeqAction_t s_place_recover_ring3_actions[] =
{
    { ACT_SERVO1,   30.0f },               /* 1. 1号舵机 -> 30° */
    { ACT_SERVO2,   PLACE_SERVO2_FIRST_DEG }, /* 2. 2号舵机 -> 上一次角度 +90°（按顺序覆盖） */
    { ACT_STEPPER2, 1.9f },                 /* 3. 步进2 +1.9 圈 */
    { ACT_STEPPER1, -3.28f },               /* 4. 步进1 -3.28 圈 */
    { ACT_SERVO3,   0.0f },                 /* 5. 3号舵机 -> 0° */
    { ACT_STEPPER1, 3.28f },                /* 6. 步进1 +3.28 圈 */
    { ACT_STEPPER2, -1.9f },                /* 7. 步进2 -1.9 圈 */
    { ACT_SERVO1,   242.0f },               /* 8. 1号舵机 -> 242° */
    { ACT_STEPPER1, -1.1f },                /* 9. 步进1 -1.1 圈 */
    { ACT_SERVO3,   40.0f },                /* 10. 3号舵机 -> 40° */
    { ACT_STEPPER1, 1.1f },                 /* 11. 步进1 +1.1 圈 */
//    { ACT_SERVO1,   70.0f },                /* 12. 1号舵机 -> 70° */
};
#define PLACE_RECOVER_RING3_ACTION_COUNT  ((u8)(sizeof(s_place_recover_ring3_actions) / sizeof(s_place_recover_ring3_actions[0])))



/* 执行一条放置动作：步进等转完，舵机等 PLACE_SERVO_GAP_MS */
static void Place_DoAction(const SeqParams_t *p, const SeqAction_t *a)
{
    u8 kind;
    SeqAction_t act;

    act = *a;
    if (act.kind == ACT_SERVO2)
    {
        act.value = s_place_servo2_deg;   /* 按当前放置顺序覆盖2号舵机角度 */
    }

    kind = act.kind;
    KeySeq_DoAction(p, &act);

    s_place_act_tick = Tick_Get();
    s_place_act_busy = 1U;

    if (kind == ACT_STEPPER1)
    {
        s_place_act_axis = 1U;
    }
    else if (kind == ACT_STEPPER2)
    {
        s_place_act_axis = 2U;
    }
    else
    {
        s_place_act_axis = 0U;      /* 舵机：等固定间隙 */
        if (kind == ACT_SERVO3) { s_place_servo_gap_ms = PLACE_SERVO_GAP_FAST_MS; }
        else                    { s_place_servo_gap_ms = PLACE_SERVO_GAP_MS; }
    }
}

/* 上一条放置动作是否还在进行 */
static u8 Place_WaitBusy(void)
{
    if (s_place_act_axis == 1U)
    {
        return (Stepper_IsBusy(STEPPER_AXIS_1) != 0U) ? 1U : 0U;
    }
    if (s_place_act_axis == 2U)
    {
        return (Stepper_IsBusy(STEPPER_AXIS_2) != 0U) ? 1U : 0U;
    }

    return (Tick_Elapsed(s_place_act_tick) < s_place_servo_gap_ms) ? 1U : 0U;
}

/* 测试模式：不跑三圆对位，直接按给定动作表执行 */
static u8 Place_RunActions(const SeqAction_t *acts, u8 count, const SeqParams_t *p)
{
    Hold_Service();        /* 没在动就锁轮，在动就放开 */

    if (s_place_act_busy != 0U)
    {
        if (Place_WaitBusy() != 0U)
        {
            return 0U;
        }
        s_place_act_busy = 0U;
    }

    if (s_place_act_idx >= count)
    {
        return 1U;
    }

    Place_DoAction(p, &acts[s_place_act_idx]);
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


/* 机械臂动作做完以后，把车头转回对位完成时记下的角度。
   返回 1 = 已经到位（或不用转），0 = 还在转 */
static u8 Place_TurnBack(void)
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

static u8 Place_Task(const SeqParams_t *p)
{
    s16 cx[3];
    s16 cy[3];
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

    if (s_place_started == 0U)
    {
        Place_LoadQR(s_place_round);
        Place_Reset();
        s_place_yaw_ok     = 0U;   /* 上一个站点记的角度作废，别拿去回正 */
        s_place_started    = 1U;
        s_place_start_tick = Tick_Get();
        s_place_frames     = MaixCAM_CircleFrames();
        s_place_last_circle_tick = Tick_Get();
        return 0U;
    }


    /* 对位完成之后：执行放置动作；动作全部跑完才返回 1 */
    if (s_place_phase == 1U)
    {
        u8 done;
        u8 ring;
        u8 ri;

        if (s_place_seq_idx >= ((s_place_skip_recover != 0U)
                                ? PLACE_ORDER_COUNT
                                : (2U * PLACE_ORDER_COUNT)))
        {
            Hold_Release();
            Mecanum_Stop();
            return 1U;   /* 批次不在这里切：s_place_round 在每次原料抓取时按批次设好 */
        }

        if (s_place_seq_idx < PLACE_ORDER_COUNT)
        {
            ring = s_place_order[s_place_seq_idx];
            s_place_servo2_deg = PLACE_SERVO2_DEG(s_place_seq_idx);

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
        else
        {
            ri   = s_place_seq_idx - PLACE_ORDER_COUNT;
            ring = s_place_order[ri];
            s_place_servo2_deg = PLACE_SERVO2_DEG(ri);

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
            s_place_seq_idx++;
        }

        return 0U;
    }

    if (CarPID_GetState() == CARPID_RUNNING)
    {
        return 0U;                      /* 上一次修正还没走完 */
    }

    /* 对位超过 12 秒仍未完成：不再等圆环，直接进入放置，避免一直 RING_OFF 不动作 */
    /* 没对完位不执行放置动作：原来 12 秒超时会不管误差直接放，误差太大 */

    if ((MaixCAM_HasCircles() == 0U) || (MaixCAM_CircleFrames() == s_place_frames))
    {
        /* 连续 PLACE_WAIT_TIMEOUT_MS 收不到有效圆环帧才放弃；对位拖久一点不算 */
        if (Tick_Elapsed(s_place_last_circle_tick) >= PLACE_WAIT_TIMEOUT_MS)
        {
            return 1U;                  /* 一直凑不齐圆，放弃对位 */
        }
        return 0U;                      /* 等新的一帧圆坐标 */
    }
    s_place_frames = MaixCAM_CircleFrames();
    s_place_last_circle_tick = Tick_Get();

    MaixCAM_GetCircles(cx, cy);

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
        s_place_phase    = 1U;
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
        s_place_phase    = 1U;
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
                if (s_place_gain_y > 1.00f) { s_place_gain_y = 1.00f; }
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
                if (s_place_gain_x > 1.00f) { s_place_gain_x = 1.00f; }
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


int main(void)
{
    u32 qr_baud;                /* 二维码模块识别到的波特率，0 = 没识别到 */
    u8  oled_ok;                /* 1 = OLED 有 I2C 应答 */
    u32 last_ui;                /* 上次刷屏的时间 */
    SeqParams_t seq;            /* 上电角度和步进速度，从【搬运物料参数】填入 */

    u8 action_count = (u8)(sizeof(actions) / sizeof(actions[0]));

    /* ===== 上电初始角和步进速度：统一在文件开头【搬运物料参数】里改 ===== */
    seq.step_freq_hz     = GRAB_STEP_FREQ_HZ;
    seq.servo1_init_deg  = GRAB_SERVO1_INIT_DEG;
    seq.servo2_init_deg  = GRAB_SERVO2_INIT_DEG;
    seq.servo3_init_deg  = GRAB_SERVO3_INIT_DEG;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init(168);
    KEY_Init();
    LED_Init();

    Demo_Blink(2U);             /* 上电灯闪 2 下：程序跑起来了 */

    OLED_IIC_Init();
    oled_ok = (OLED_IIC_Probe() == 0U) ? 1U : 0U;

    Motor_Init();
    TIM2_PWM_Init(MOTOR_PWM_ARR, MOTOR_PWM_PSC);
    Mecanum_Stop();             /* 上电先把四个轮子刹住 */

    WheelEncoder_Init();
    Motion_Init();              /* CarPID 启动时会调用 Motion_Abort()，先初始化 */

    /* X42S 两轴步进：TIM1 双通道脉冲 + DIR */
    Stepper_Init();

    /* 舵机：1 号 PD12、2 号 PD13 是 359° 舵机，3 号 PD14 是 180° 舵机。
       上电角度统一在 main() 开头的 seq.servoX_init_deg 里改。 */
    Servo_Init();
    Servo_SetAngle(SERVO_1, seq.servo1_init_deg);
    Servo_SetAngle(SERVO_2, seq.servo2_init_deg);
    Servo_SetAngle(SERVO_3, seq.servo3_init_deg);

    /* 串口屏：USART1 PA9=TX -> 屏的 RX，PA10=RX <- 屏的 TX（专用） */
    USART1_Init(SCREEN_UART_BAUD);

    /* MaixCAM2 视觉模块：USART3 PD8=TX / PD9=RX。
       A21(TX) -> PD9 收坐标；PD8 -> A22(RX) 发 001_OK；GND 必须共地 */
    MaixCAM_Init(MAIXCAM_BAUD);

    /* 二维码 QL3301L：UART5 PC12=TX -> 模块 PIN4 RXD，PD2=RX <- 模块 PIN5 TXD。
       上电自动识别 9600/115200/57600/38400/19200，并读回模块 0x0000 的高 6 位 */
    qr_baud = QR_InitAuto();

    /* QL3301L 上电比 STM32 慢：冷启动第一次可能还没起来，等 1 秒再试一次。
       按复位时模块一直有电，所以第一次就能成功；这里补上冷启动的等待。 */
    if (qr_baud == 0U)
    {
        delay_ms(1000U);
        qr_baud = QR_InitAuto();
    }

    s_qr_ok        = (qr_baud != 0U) ? 1U : 0U;
    s_qr_boot_tick = Tick_Get();
    USART1_SendTxt((s_qr_ok != 0U) ? "QR OK" : "QR FAIL");

    /* PA0 长按：二维码自动/手动切换 + 触发；短按仍归 K1 */
    KEY_SetLongPressHandler(QR_KeyLongPress);

    /* 新 IMU：只探测模块、配置 PD10/PD11，不做校准。
       接线不稳时模块校准容易失败，甚至把 yaw 的输出坐标翻掉
       （实测校准后逆时针方向反了），所以这里不调 IMU_CalibrateImu()。
       偶发的 0/0/0 坏帧由 IMU_Task() 过滤。 */
    IMU_Init();

    /* PID 运动层要在 IMU 初始化之后，Init 时把当前姿态记成 yaw 零点 */
    CarPID_Init();

    /* A* 场地栅格地图：只在 RAM 里建表，不动电机 */
    Nav_Init();

    if (oled_ok == 0U)          /* OLED 没应答：LED2 常亮 1 秒提示接线 */
    {
        LED2 = 0;
        delay_ms(1000);
        LED2 = 1;
    }

    OLED_IIC_Clear();           /* 清屏 */
    if (Stepper_DemoShowBoot() == 0U)
    {
        Oled_Show(1U);
    }

    /* 开机在 OLED 第 4 行显示二维码模块识别结果，8 秒后恢复状态行 */
    s_qr_oled_active = 1U;
    s_qr_oled_tick   = Tick_Get();
    QR_OledShow((s_qr_ok != 0U) ? "QR OK" : "QR FAIL");

    last_ui = Tick_Get();

    /* 二维码模块还没装：先用固定的任务码，真扫到码后会被覆盖 */
    QR_ParseGroups("321+123+312+213");

    while (1)
    {
        /* IMU 姿态更新：CarPID 的 yaw 全靠这里推进 */
        IMU_Task();

        /* PID 运动状态机：内部按 10ms 一次控制，这里可以每圈都调 */
        CarPID_Task();
#if GRAB_PLACE_TEST_ENABLE
        QR_Task();
        MaixCAM_Task();
        (void)Seq_Start;   /* 旧测试路径保留编译引用，避免 unused 警告 */
        (void)Place_Task;  /* 对位版本保留编译引用；测试模式走 Place_RunRing2Actions */
        (void)s_ring_tick;
        (void)Seq_Task;
        (void)KeySeq_Task;

        if (s_test_state == TEST_GRAB)
        {
            if (Grab_Task(&seq, actions, action_count) != 0U)
            {
                s_test_state = TEST_STEP;
                /* 抓完额外步进回位：TEST_AFTER_GRAB_REVS 当前为 0 = 不额外转 */
                (void)Stepper_TurnRevs(TEST_AFTER_GRAB_AXIS,
                                       TEST_AFTER_GRAB_REVS,
                                       seq.step_freq_hz, 0);
            }
        }
        else if (s_test_state == TEST_STEP)
        {
            if (Stepper_IsBusy(TEST_AFTER_GRAB_AXIS) == 0U)
            {
                s_test_state = TEST_WAIT_PLACE;
            }
        }
        else if (s_test_state == TEST_PLACE)
        {
            u8 done;
            u8 ring;

            ring = s_place_order[s_test_place_idx];
            s_place_servo2_deg = PLACE_SERVO2_DEG(s_test_place_idx);

            if (ring == 2U)
            {
                done = Place_RunRing2Actions(&seq);
            }
            else if (ring == 1U)
            {
                done = Place_RunRing1Actions(&seq);
            }
            else
            {
                done = Place_RunRing3Actions(&seq);
            }

            if (done != 0U)
            {
                Place_Reset();
                if ((s_test_place_idx + 1U) < PLACE_ORDER_COUNT)
                {
                    s_test_place_idx++;             /* 按顺序下一个圆环 */
                    s_test_state = TEST_DONE;
                }
                else
                {
                    s_test_recover_idx = 0U;
                    s_test_state = TEST_RECOVER;
                }
            }
        }

        else if (s_test_state == TEST_RECOVER)
        {
            u8 done;
            u8 ring;

            ring = s_place_order[s_test_recover_idx];
            s_place_servo2_deg = PLACE_SERVO2_DEG(s_test_recover_idx);

            if (ring == 2U)
            {
                done = Place_RunRecoverRing2Actions(&seq);
            }
            else if (ring == 1U)
            {
                done = Place_RunRecoverRing1Actions(&seq);
            }
            else
            {
                done = Place_RunRecoverRing3Actions(&seq);
            }

            if (done != 0U)
            {
                Place_Reset();
                if ((s_test_recover_idx + 1U) < PLACE_ORDER_COUNT)
                {
                    s_test_recover_idx++;
                }
                else
                {
                    s_test_pass_done = 1U;
                    s_test_state = TEST_DONE;
                }
            }
        }


        if ((Tick_Elapsed(last_ui) >= OLED_PERIOD_MS) && (CarPID_InSlowZone() == 0U))
        {
            last_ui = Tick_Get();
            Test_Show();
        }

        if (KEY_Scan(0) == WKUP_PRES)
        {
            if (s_test_state == TEST_IDLE)
            {
                MaixCAM_SendString("RING_OFF\n");
                s_ring_mode = 0U;
                Grab_Reset();
                Place_Reset();
                s_grab_openloop = (TEST_GRAB_SKIP_ALIGN != 0) ? 1U : 0U;
                s_test_place_idx = 0U;
                s_test_recover_idx = 0U;
                s_test_pass_done = 0U;
                s_test_state = TEST_GRAB;
            }
            else if ((s_test_state == TEST_WAIT_PLACE) || (s_test_state == TEST_DONE))
            {
                MaixCAM_SendString("RING_OFF\n");
                s_ring_mode = 0U;
                Place_Reset();
                if ((s_test_state == TEST_DONE) && (s_test_pass_done != 0U))
                {
                    s_test_place_idx = 0U;
                    s_test_pass_done = 0U;
                }
                s_test_state = TEST_PLACE;
            }
            else
            {
                CarPID_Stop();
                Stepper_Stop(STEPPER_AXIS_1);
                Stepper_Stop(STEPPER_AXIS_2);
                Grab_Reset();
                Place_Reset();
                if (s_ring_mode != 0U)
                {
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;
                }
                s_test_recover_idx = 0U;
                s_test_pass_done = 0U;
                s_test_state = TEST_IDLE;
            }
        }

        IMU_SetStationary((CarPID_GetState() == CARPID_RUNNING) ? 0U : 1U);
        continue;
#endif


#if !GRAB_PLACE_TEST_ENABLE
#if NAV_DEMO_ENABLE
        /* ===== A* 导航：启停区 1 出发，K1 启动 / 中止 =====
           原料区抓取、粗加工区三圆对位已接入；扫码收到即刻放行，
           粗加工区取料 / 暂存区动作后续再接。 */
        QR_Task();
        MaixCAM_Task();
        Nav_Task();

        /* 车还在动就不刷屏：整屏 I2C 要几十毫秒，正好卡在转弯/刹车中间，
           这段时间轮子按上一次的速度跑，转出来的角度就忽多忽少。
           停下来再刷，屏幕上的数反而好读。 */
        if ((Tick_Elapsed(last_ui) >= OLED_PERIOD_MS) &&
            (CarPID_GetState() != CARPID_RUNNING))
        {
            last_ui = Tick_Get();
            Nav_Show();

            /* 原料区抓取期间用第 4 行覆盖显示抓取状态，粗加工区对位时不覆盖 */
            if ((Nav_ActionBusy() != 0U) && (Nav_ActionIsPlace() == 0U) &&
                (Nav_ActionIsQr() == 0U))
            {
                Grab_ShowDebug();
            }
        }

        /* 原料区自动抓取 / 粗加工区三圆视觉对位：导航等动作完成时推进 */
        if (Nav_ActionBusy() != 0U)
        {
            if (Nav_ActionIsPlace() != 0U)
            {
                if (s_place_turning_back != 0U)
                {
                    /* 机械臂动作已经做完，把车头转回对位完成时记下的角度 */
                    if (Place_TurnBack() != 0U)
                    {
                        s_place_turning_back = 0U;
                        s_place_yaw_ok       = 0U;
                        Nav_ActionDone();
                    }
                }
                else
                {
                /* 只有到粗加工区才让摄像头找三个圆；
                   原料区抓物料时圆检测完全关掉，不占算力也不画多余的框 */
                if ((s_ring_mode == 0U) || (Tick_Elapsed(s_ring_tick) >= 2000U))
                {
                    MaixCAM_SendString("RING\n");
                    s_ring_mode  = 1U;
                    s_ring_tick  = Tick_Get();
                }

                s_place_skip_recover = Nav_ActionIsStore();  /* 暂存区只放不收 */
                if (Place_Task(&seq) != 0U)
                {
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;

                    if (Nav_ActionIsStore() == 0U)
                    {
                        /* 粗加工区：放完+回收完，1 号舵机回 70 度、3 号舵机到 90 度再走 */
                        Servo_SetAngle(SERVO_1, 70.0f);
                        Servo_SetAngle(SERVO_3, 90.0f);
                    }
                    else
                    {
                        /* 暂存区：把机械臂摆回抓取前姿态（1 号 70、3 号 90、
                           2 号上电角），第二次到原料区就能跳过初始化直接对位 */
                        Servo_SetAngle(SERVO_1, 70.0f);
                        Servo_SetAngle(SERVO_3, 90.0f);
                        Servo_SetAngle(SERVO_2, GRAB_SERVO2_INIT_DEG);
                        s_servo2_deg       = GRAB_SERVO2_INIT_DEG;
                        s_servo2_deg_valid = 0U;   /* 相对角度从 37 重新算 */
                    }

                    /* 对位+放置完成后继续沿路线走（取料 / 暂存区 / 回启停区） */
                    Place_Reset();
                    /* 暂存区和粗加工区一样：放完不再“转回正”，
                       直接以当前车头作为新的绝对角度继续，导航下一站会重新锚定。 */
                    Nav_ActionDone();
                }
                }
            }
            else if (Nav_ActionIsQr() != 0U)
            {
                /* 二维码位：等 QR_Task 扫到后 Nav_QrReady() 放行，不启动抓取 */
            }
            else if (Grab_Task(&seq, actions, action_count) != 0U)
            {
                Nav_ActionDone();
            }
        }

        /* PE1：从启停区 2 出发。流程和启停区 1 完全一样，
           只有起步位置和斜走方向不同，二维码之后走同一条路线。 */
        if (KEY2_Scan() == KEY2_PRES)
        {
            if ((Nav_IsRunning() == 0U) &&
                (CarPID_YawReady() != 0U) &&
                (IMU_IsCalibrating() == 0U) &&
                (CarPID_GetState() != CARPID_RUNNING))
            {
                Grab_Reset();
                Place_Reset();
                s_place_round = 0U;
                Nav_SelectZone(NAV_ZONE_2);   /* PE1：从启停区 2 出发 */
                Nav_Start();
            }
            Nav_Show();
        }

        if (KEY_Scan(0) == WKUP_PRES)
        {
            if (Nav_IsRunning() != 0U)
            {
                Nav_Stop();
                Stepper_Stop(STEPPER_AXIS_1);
                Stepper_Stop(STEPPER_AXIS_2);
                Place_Reset();
                Grab_Reset();
                if (s_ring_mode != 0U)
                {
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;
                }
            }
            else if ((CarPID_YawReady() != 0U) &&
                     (IMU_IsCalibrating() == 0U) &&
                     (CarPID_GetState() != CARPID_RUNNING))
            {
                Grab_Reset();   /* 新的一轮：抓取流程从头开始，顺序用第一批 */
                Place_Reset();  /* 对位状态也从头开始 */
                s_place_round = 0U;
                Nav_SelectZone(NAV_ZONE_1);   /* K1：从启停区 1 出发 */
                Nav_Start();
            }

            Nav_Show();
        }

        /* 旧的 K1 单步 / 状态机路径在 NAV 模式下不使用，保留编译引用
           （actions / action_count 已由上面的 Grab_Task 使用） */
        (void)Seq_Start;
        (void)Seq_Task;
        (void)KeySeq_Task;
        (void)actions;
        (void)action_count;
        /* 抓取/放置动作进行中（机械臂在动、车在振）不算静止：
           否则 yaw 漂移估计会被振动带偏，而这个估计正好用在抓完后那一脚转弯上。
           动作做完会自动恢复更新，补偿本身一直照常累计。 */
        IMU_SetStationary(((CarPID_GetState() == CARPID_RUNNING) ||
                           (Nav_ActionBusy() != 0U)) ? 0U : 1U);
        continue;
#else


        /* 当前步骤走完就自动接下一步，整个状态跑完就停下 */
        Seq_Task();

        /* 漂移估计：只有车停下时才让 IMU 继续修正（跑的时候车头在动） */
        IMU_SetStationary((CarPID_GetState() == CARPID_RUNNING) ? 0U : 1U);

        /* 二维码：UART5 收到一整行就发到串口屏的 t0 控件 */
        QR_Task();

        /* MaixCAM2：把 USART3 收到的整行 "x,y" 解析出来，给 Oled_Show 显示 */
        MaixCAM_Task();

        /* PA0 长按的二维码动作在 KEY_Scan() 里回调，这里不用再轮询 */

        /* 定时刷新屏幕。快到目标时（慢速区）暂停刷屏，
           别让几十毫秒的 I2C 把刹车判断拖晚 */
        if (Tick_Elapsed(last_ui) >= OLED_PERIOD_MS)
        {
            last_ui = Tick_Get();
            if ((Stepper_DemoEnabled() == 0U) && (CarPID_InSlowZone() == 0U))
            {
                Oled_Show(0U);
            }
        }

        /* 搬运物料按键流程（GRAB_SEQ_ENABLE = 1 时启用）：
           返回 1 表示这次按键已经被动作表消费，不再进下面的小车 K1 流程。 */
        if (GRAB_SEQ_ENABLE != 0)
        {
            if (KeySeq_Task(&seq, actions, action_count) != 0U)
            {
                continue;
            }
        }

        /* K1 按下：正在跑就停；停着就切到下一个状态，直接发车 */
        if (KEY_Scan(0) != WKUP_PRES)
        {
            continue;
        }

        if (CarPID_GetState() == CARPID_RUNNING)
        {
            CarPID_Stop();
            g_seq_active = 0U;      /* 手动停车，后面的步骤不再自动接 */
            g_gap_active = 0U;      /* 正在等停稳的话也一起取消 */
            g_step_idx   = 0U;
        }
        else
        {
            u8 next = (u8)((g_state_idx + 1U) % SEQ_STATE_COUNT);

            /* IMU 没就绪也允许跑第一段不是原地转的状态（直行 / 斜走 / 横移），
               只是没有航向修正；原地转必须有 IMU，否则会转飞。 */
            if ((CarPID_YawReady() != 0U) ||
                (s_seq_defs[next].steps[0].type != STEP_TURN))
            {
                /* 切换到下一个状态（跑完 / 停车后再按都是切下一个，循环）。
                   状态号上电时是最后一个，所以第一次按会切到状态 1 */
                g_state_idx  = next;
                g_step_idx   = 0U;
                g_seq_active = 0U;
                g_gap_active = 0U;  /* 取消上一步留下的停稳计时 */

                Seq_Start();        /* 状态已切换，直接发车 */
            }
        }
        /* 原地转且 IMU 没就绪时不发车，第 1/4 行会显示 IMU -- / WAIT IMU */

        Oled_Show(1U);          /* 按键后马上刷一屏，不用等下一个周期 */
        last_ui = Tick_Get();
#endif
#endif /* !GRAB_PLACE_TEST_ENABLE */
    }
}
