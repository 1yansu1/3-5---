#include "stepper_demo.h"
#include "stepper.h"
#include "x42s.h"
#include "oled_i2c.h"
#include "key.h"
#include "led.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>

/*
 * X42S 是内部闭环，但脉冲控制下如果负载突然变大、加速太猛或机械卡住，
 * 它内部的跟随误差会变大，最后触发堵转保护（屏幕 Clogging Protect!、蓝灯常亮、
 * 驱动器关闭）。这个文件做三件事：
 *
 *   1) 每次转完读 0x37 位置误差：
 *        |err| <= 0.8°   认为到位；
 *        0.8° < |err| <= 45°  按误差补发脉冲（正误差往正方向补，负误差往负方向补）；
 *        |err| > 45°     认为堵住/方向或细分不对，不再硬补，直接显示 ST/大误差。
 *
 *   2) 读到堵转标志（状态位 bit2/bit3）时，发 0E 52 6B 清堵转保护，
 *      并把该轴频率降到 3/4，下一次按 K1 用更低的速度，减少再次堵转。
 *
 *   3) 补误差最多补 3 次，补不回来就停，避免在机械死点上反复顶。
 *
 * 说明：X42S 的堵转保护默认 Clog_Ms=2000ms，真卡住时它自己会先关驱动；
 * 我们清保护后按误差补，能救回“卡一下”的丢步；如果是机械死点，补 3 次
 * 还回不来就会显示 ST，这时要查负载/电流/速度，不能靠软件硬顶。
 */

#define STEPPER_ERR_TOL_DEG     0.8f
#define STEPPER_ERR_MAX_DEG     10.0f

/* 第 4 行的轴/方向状态，正好 16 个字符 */
static const char *Stepper_DemoStr(u8 axis, u8 positive, u8 running)
{
    if (running != 0U)
    {
        if (axis == 0U)
        {
            return (positive != 0U) ? "M1 FWD RUN      " : "M1 REV RUN      ";
        }
        return (positive != 0U) ? "M2 FWD RUN      " : "M2 REV RUN      ";
    }

    if (axis == 0U)
    {
        return (positive != 0U) ? "READY M1 FWD    " : "READY M1 REV    ";
    }
    return (positive != 0U) ? "READY M2 FWD    " : "READY M2 REV    ";
}

/* 第 3 行显示误差；valid=0 表示串口没读到，显示 -- */
static void Stepper_ShowError(u8 axis, u8 valid, float err, u8 status)
{
    char line[17];
    int  e100;
    char sign;
    u8   n;

    memset(line, ' ', 16U);
    line[16] = '\0';

    if (valid == 0U)
    {
        n = (u8)sprintf(line, "M%u ERR  --", (unsigned)(axis + 1U));
    }
    else
    {
        if (err < 0.0f)
        {
            sign = '-';
            e100 = (int)(-err * 100.0f);
        }
        else
        {
            sign = '+';
            e100 = (int)(err * 100.0f);
        }

        if (e100 > 9999)
        {
            e100 = 9999;
        }

        if ((status & 0x0CU) != 0U)
        {
            n = (u8)sprintf(line, "M%u ERR %c%d.%02d ST",
                            (unsigned)(axis + 1U), sign, e100 / 100, e100 % 100);
        }
        else if ((status & 0x02U) != 0U)
        {
            n = (u8)sprintf(line, "M%u ERR %c%d.%02d OK",
                            (unsigned)(axis + 1U), sign, e100 / 100, e100 % 100);
        }
        else
        {
            n = (u8)sprintf(line, "M%u ERR %c%d.%02d",
                            (unsigned)(axis + 1U), sign, e100 / 100, e100 % 100);
        }
    }

    if (n < 16U)
    {
        line[n] = ' ';
    }
    line[16] = '\0';
    OLED_IIC_ShowString(3, 1, line);
}

/*
 * 转一圈并读误差：
 *   主转动固定用 g_stepper_demo_freq_hz，堵转后不再永久降速。
 *   转完读 0x37：
 *     |err| <= 0.8°       显示 OK；
 *     有堵转标志          发 0E 52 6B 清保护，本次不再补脉冲，避免顶着死点推；
 *     默认不自动补脉冲（main.c 的 STEPPER_AUTO_CORRECT 可开）。
 *   打开自动补脉冲时：误差要两次读数稳定、|err|<=10°、只补一次，补的速度减半，
 *   主转动频率不变，所以不会越堵越慢。
 */
static u8 Stepper_CorrectAxis(u8 axis, float revs, u8 positive,
                              float *final_err, u8 *final_status, u8 *valid)
{
    float lost = 0.0f;
    float err = 0.0f;
    float err2 = 0.0f;
    float diff;
    float corr;
    u8 status = 0U;
    u8 ok = 0U;

    *final_err = 0.0f;
    *final_status = 0U;
    *valid = 0U;

    /* 上一轮如果停在堵转保护里，先清掉；不降速 */
    if (X42S_ReadStatus(axis, &status) == X42S_OK)
    {
        if ((status & 0x0CU) != 0U)
        {
            (void)X42S_ClearStall(axis);
            delay_ms(50);
        }
    }

    /* 主转动：永远用设定频率，不再因为堵转改 s_freq */
    (void)Stepper_TurnRevs((StepperAxis_t)axis,
                           (positive != 0U) ? revs : -revs,
                           g_stepper_demo_freq_hz, &lost);
    delay_ms(100);

    if (X42S_ReadStatus(axis, &status) != X42S_OK)
    {
        status = 0U;
    }

    if ((status & 0x0CU) != 0U)
    {
        /* 堵转：保留 ST 显示，清保护，但本次不再补脉冲 */
        *final_status = status;
        (void)X42S_ClearStall(axis);
        delay_ms(50);

        if (X42S_ReadError(axis, &err) == X42S_OK)
        {
            *valid = 1U;
            *final_err = err;
        }
        return 0U;
    }

    if (X42S_ReadError(axis, &err) != X42S_OK)
    {
        return 0U;
    }

    *valid = 1U;
    *final_err = err;
    *final_status = status;

    if ((err <= STEPPER_ERR_TOL_DEG) && (err >= -STEPPER_ERR_TOL_DEG))
    {
        return 1U;
    }

    /* 默认关闭自动补脉冲：X42S 自己闭环，外面再补容易顶死点 */
    if (g_stepper_auto_correct == 0U)
    {
        return 0U;
    }

    if ((err > STEPPER_ERR_MAX_DEG) || (err < -STEPPER_ERR_MAX_DEG))
    {
        return 0U;
    }

    /* 再读一次，误差稳定才补，避免把“还在收敛”的误差当成丢步 */
    delay_ms(100);
    if (X42S_ReadError(axis, &err2) != X42S_OK)
    {
        return 0U;
    }
    *final_err = err2;

    if ((err2 <= STEPPER_ERR_TOL_DEG) && (err2 >= -STEPPER_ERR_TOL_DEG))
    {
        return 1U;
    }
    if ((err2 > STEPPER_ERR_MAX_DEG) || (err2 < -STEPPER_ERR_MAX_DEG))
    {
        return 0U;
    }

    /* 两次误差符号变了，说明还在动；差太多也不补 */
    if (((err > 0.0f) && (err2 < 0.0f)) ||
        ((err < 0.0f) && (err2 > 0.0f)))
    {
        return 0U;
    }
    diff = (err > err2) ? (err - err2) : (err2 - err);
    if (diff > 1.0f)
    {
        return 0U;
    }

    /* 只补一次，补的时候频率减半；主频率不变 */
    corr = err2 / 360.0f;
    (void)Stepper_TurnRevs((StepperAxis_t)axis, corr,
                           g_stepper_demo_freq_hz / 2U, &lost);
    delay_ms(100);

    if (X42S_ReadError(axis, &err) == X42S_OK)
    {
        *valid = 1U;
        *final_err = err;
    }
    if (X42S_ReadStatus(axis, &status) == X42S_OK)
    {
        *final_status = status;
    }

    if ((err <= STEPPER_ERR_TOL_DEG) && (err >= -STEPPER_ERR_TOL_DEG))
    {
        ok = 1U;
    }
    return ok;
}

u8 Stepper_DemoEnabled(void)
{
    return (g_stepper_demo_enable != 0U) ? 1U : 0U;
}

void Stepper_DemoInit(void)
{
    if (g_stepper_demo_enable == 0U)
    {
        return;
    }

    Stepper_Init();
    X42S_Init();
}

u8 Stepper_DemoShowBoot(void)
{
    if (g_stepper_demo_enable == 0U)
    {
        return 0U;
    }

    OLED_IIC_ShowString(1, 1, "STEPPER X42S    ");
    OLED_IIC_ShowString(2, 1, "K1: M1/M2 MOVE  ");
    OLED_IIC_ShowString(3, 1, "ERR FEEDBACK    ");
    OLED_IIC_ShowString(4, 1, Stepper_DemoStr(0U, 1U, 0U));
    return 1U;
}

u8 Stepper_DemoTask(void)
{
    static u8 axis = 0U;
    static u8 dir_pos[2] = { 1U, 1U };
    float revs;
    float err = 0.0f;
    u8 positive;
    u8 status = 0U;
    u8 valid = 0U;

    if (g_stepper_demo_enable == 0U)
    {
        return 0U;
    }

    if (KEY_Scan(0) != WKUP_PRES)
    {
        return 0U;
    }

    if (Stepper_IsBusy((StepperAxis_t)axis) != 0U)
    {
        return 1U;
    }

    positive = dir_pos[axis];
    dir_pos[axis] = (positive != 0U) ? 0U : 1U;
    revs = (axis == 0U) ? g_stepper_demo_revs[0] : g_stepper_demo_revs[1];

    OLED_IIC_ShowString(4, 1, Stepper_DemoStr(axis, positive, 1U));
    LED2 = 0;

    (void)Stepper_CorrectAxis(axis, revs, positive, &err, &status, &valid);

    LED2 = 1;
    Stepper_ShowError(axis, valid, err, status);

    axis = (u8)((axis + 1U) % STEPPER_AXIS_COUNT);
    OLED_IIC_ShowString(4, 1, Stepper_DemoStr(axis, dir_pos[axis], 0U));

    return 1U;
}
