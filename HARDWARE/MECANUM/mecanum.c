#include "mecanum.h"
#include "pwm.h"
#include "wheel_x42s.h"    /* 底盘四个 X42S 闭环步进 */
#include "app_config.h"

/* 取绝对值 */
static s32 Mecanum_Abs(s32 v)
{
    return (v < 0) ? -v : v;
}

/**
  * 底盘往哪走：vx 前 / vy 右 / w 右转，三个都是 -500 ~ 500
  *
  * 只算不给：把三个量拆到四个轮子上，按 MotorId_t 的顺序填进 out[0..3]
  * （左上 左下 右下 右上），超范围就整体等比缩小。
  * Mecanum_Move() 就是它加四次 Motor_SetSpeed()，结果一模一样。
  *
  * 为什么单独留一个“只算不给”的：四轮各自闭环的时候，每个轮子要知道
  * 自己该往哪边转。光看 vx / vy / w 的正负是推不出来的——横移的时候
  * 四个轮子两正两反，哪两个正是由 MECANUM_FLIP 和装轮朝向定的，
  * 只有这里算得出来。闭环层拿这份符号表配自己的速度，方向就永远和
  * Mecanum_Move() 一致，不会出现“闭环一套方向、开环另一套”。
  */
void Mecanum_Mix(s16 vx, s16 vy, s16 w, s16 *out)
{
    s32 v[4];       /* 左上 左下 右下 右上，和 MotorId_t 是同一个顺序 */
    s32 max;
    s32 a;
    s16 turn;
    u8  i;

#if MECANUM_FLIP
    /* 轮子是按另一种对角配法装的：横移、转向、斜行的左右方向整体翻过来 */
    vy = (s16)(-vy);
    w  = (s16)(-w);
#endif

    turn = (s16)((s32)w * MECANUM_TURN_GAIN / 100);

    /* 公式和 mecanum.h 文件头那份一样，只是存放顺序换成了 MotorId_t 的顺序：
       A(左上)=vx+vy+w   D(右上)=vx-vy-w   B(左下)=vx-vy+w   C(右下)=vx+vy-w */
    v[0] = (s32)vx + vy + turn;     /* 左上 MOTOR_leftup    */
    v[1] = (s32)vx - vy + turn;     /* 左下 MOTOR_leftdown  */
    v[2] = (s32)vx + vy - turn;     /* 右下 MOTOR_rightdown */
    v[3] = (s32)vx - vy - turn;     /* 右上 MOTOR_rightup   */

    /* 归一化：三个量一起给（比如 vx=300、vy=300）会算到 600，
       超过 MECANUM_MIX_MAX 就按最大的那个等比缩小，方向比例不变 */
    max = 0;
    for (i = 0U; i < 4U; i++)
    {
        a = Mecanum_Abs(v[i]);
        if (a > max)
        {
            max = a;
        }
    }

    if (max > (s32)MECANUM_MIX_MAX)
    {
        for (i = 0U; i < 4U; i++)
        {
            v[i] = v[i] * (s32)MECANUM_MIX_MAX / max;
        }
    }

    for (i = 0U; i < 4U; i++)
    {
        out[i] = (s16)v[i];
    }
}

/* 底盘往哪走：前 / 右 / 右转，一步到位把四个轮子都发出去 */
void Mecanum_Move(s16 vx, s16 vy, s16 w)
{
    s16 v[MOTOR_COUNT];
    u8  i;

    Mecanum_Mix(vx, vy, w, v);

    for (i = 0U; i < (u8)MOTOR_COUNT; i++)
    {
        Motor_SetSpeed((MotorId_t)i, v[i]);
    }
}

/* 四个轮子一起刹车 */
void Mecanum_Stop(void)
{
    /* 四个轮子换成闭环步进以后，停车 = 四个电机速度给 0（闭环锁住） */
    WheelX_StopAll();
}
