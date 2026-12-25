#ifndef __APP_TASK_H
#define __APP_TASK_H

#include "sys.h"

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

/* 动作表 actions[] 的条数（定义在 app_task.c） */
extern const u8 g_action_count;
extern SeqAction_t actions[];

/* 和 main() 主循环共用的状态，定义在 app_task.c */
extern u8    s_qr_ok;
extern u32   s_qr_boot_tick;
extern u8    s_qr_oled_active;
extern u32   s_qr_oled_tick;
extern u8    s_ring_mode;
extern u32   s_ring_tick;
extern u8    s_place_round;
extern u8    s_place_skip_recover;
extern u8    s_place_yaw_ok;
extern u8    s_place_turning_back;
extern s32   s_grab_align_fwd_mm;
extern float s_servo2_deg;
extern u8    s_servo2_deg_valid;

/* main.c 调用的任务函数 */
void Demo_Blink(u8 times);
void Oled_Show(u8 force);
void QR_ParseGroups(const char *line);
void QR_OledShow(const char *line);
void QR_TaskCodeShow(void);   /* 串口屏优先显示当前任务码（二维码区/扫码后锁定） */
void QR_Task(void);
void Grab_Reset(void);
u8   Grab_Task(const SeqParams_t *p, const SeqAction_t *a, u8 count);
void Grab_ShowDebug(void);
void Place_Reset(void);
u8   Place_TurnBack(void);
u8   Place_Task(const SeqParams_t *p);
u8   Place_RunNoAlignTask(const SeqParams_t *p);
char Place_Store2MaterialDigit(void);
u8   Seq_Start(void);
void Seq_Task(void);
u8   KeySeq_Task(const SeqParams_t *p, const SeqAction_t *actions, u8 count);

#endif
