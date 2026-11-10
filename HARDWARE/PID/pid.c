#include "pid.h"

//////////////////////////////////////////////////////////////////////////////////
// 通用 PID 控制器实现。算法说明、单位、调参思路见 pid.h 文件头。
//////////////////////////////////////////////////////////////////////////////////

/* 取绝对值 */
static float PID_Abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

/* 把输出限幅换成积分限幅的默认值：取 out_min / out_max 里绝对值大的那个 */
static float PID_DefaultILimit(float out_min, float out_max)
{
    float a = PID_Abs(out_min);
    float b = PID_Abs(out_max);

    return (a > b) ? a : b;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    if (pid == 0)
    {
        return;
    }

    /* 上下限填反了就在这儿掰正，后面不用再防 */
    if (out_min > out_max)
    {
        float t = out_min;
        out_min = out_max;
        out_max = t;
    }

    pid->kp        = kp;
    pid->ki        = ki;
    pid->kd        = kd;
    pid->out_min   = out_min;
    pid->out_max   = out_max;
    pid->i_limit   = PID_DefaultILimit(out_min, out_max);
    pid->deadband  = 0.0f;
    pid->integral  = 0.0f;
    pid->prev_meas = 0.0f;
    pid->first     = 1U;
}

void PID_SetGains(PID_t *pid, float kp, float ki, float kd)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetOutputLimit(PID_t *pid, float out_min, float out_max)
{
    if (pid == 0)
    {
        return;
    }

    if (out_min > out_max)
    {
        float t = out_min;
        out_min = out_max;
        out_max = t;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;

    /* 输出范围缩小了的话，积分上限也跟着收一收 */
    if (pid->i_limit > PID_DefaultILimit(out_min, out_max))
    {
        pid->i_limit = PID_DefaultILimit(out_min, out_max);
    }
}

void PID_SetIntegralLimit(PID_t *pid, float i_limit)
{
    if (pid == 0)
    {
        return;
    }

    if (i_limit < 0.0f)
    {
        i_limit = 0.0f;
    }

    pid->i_limit = i_limit;

    /* 新上限比当前积分还小，就把积分直接压回去 */
    if (pid->ki != 0.0f)
    {
        if ((pid->ki * pid->integral) > i_limit)
        {
            pid->integral = i_limit / pid->ki;
        }
        else if ((pid->ki * pid->integral) < -i_limit)
        {
            pid->integral = -i_limit / pid->ki;
        }
    }
    else
    {
        pid->integral = 0.0f;
    }
}

void PID_SetDeadband(PID_t *pid, float deadband)
{
    if (pid == 0)
    {
        return;
    }

    pid->deadband = PID_Abs(deadband);
}

void PID_Reset(PID_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral  = 0.0f;
    pid->prev_meas = 0.0f;
    pid->first     = 1U;
}

float PID_Update(PID_t *pid, float setpoint, float measure, float dt)
{
    float error;
    float p_term;
    float i_term;
    float d_term;
    float i_new;
    float out;

    if ((pid == 0) || (dt <= 0.0f))
    {
        return 0.0f;
    }

    error = setpoint - measure;

    /* 小误差死区：电机、编码器都有量化噪声，没必要为 0.1 个单位的误差较劲 */
    if (PID_Abs(error) < pid->deadband)
    {
        error = 0.0f;
    }

    /* ---- 比例项 ---- */
    p_term = pid->kp * error;

    /* ---- 积分项：先试着加，再按 i_limit 限幅 ---- */
    if (pid->ki != 0.0f)
    {
        i_new  = pid->integral + error * dt;
        i_term = pid->ki * i_new;

        if (i_term > pid->i_limit)
        {
            i_term = pid->i_limit;
            i_new  = pid->i_limit / pid->ki;
        }
        else if (i_term < -pid->i_limit)
        {
            i_term = -pid->i_limit;
            i_new  = -pid->i_limit / pid->ki;
        }
    }
    else
    {
        i_new  = 0.0f;
        i_term = 0.0f;
    }

    /* ---- 微分项：对测量值求微分，避免设定值跳变时的 derivative kick ---- */
    if (pid->first != 0U)
    {
        d_term        = 0.0f;       /* 第一次没有"上一次"，微分强制为 0 */
        pid->first    = 0U;
    }
    else
    {
        d_term = -pid->kd * (measure - pid->prev_meas) / dt;
    }

    out = p_term + i_term + d_term;

    /* ---- 输出限幅 + 抗饱和 ----
       输出已经顶住了、误差还在往同一个方向推，就把这次积分退回去。
       否则积分会一直涨，松开车的时候会突然冲一下 */
    if (out > pid->out_max)
    {
        out = pid->out_max;
        if ((error > 0.0f) && (pid->ki != 0.0f))
        {
            i_new = pid->integral;
        }
    }
    else if (out < pid->out_min)
    {
        out = pid->out_min;
        if ((error < 0.0f) && (pid->ki != 0.0f))
        {
            i_new = pid->integral;
        }
    }

    pid->integral  = i_new;
    pid->prev_meas = measure;

    return out;
}
