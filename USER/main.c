/**
  ******************************************************************************
  * @file    main.c
  * @brief   程序入口：上电初始化 + 主循环。
  *          具体任务函数（二维码 / 抓取 / 放置 / 屏幕）在 USER/app_task.c，
  *          可调参数在 USER/app_config.h，两边都包含同一份。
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
#include "radar_app.h"

#if (RAW_MID_TURN_TEST != 0)
/* Raw-area experiment:
   1) record A, turn -180 (through the route's 90-deg escape heading)
   2) grab
   3) record B at the end of the 180, then turn back by (A-B)/2
      so the car ends at the midpoint of the actual 180.
   The caller then tells Nav that the car is at nominal heading 90. */
static u8 RawMidTurn_Task(const SeqParams_t *seq, const SeqAction_t *actions, u8 action_count)
{
    static u8    state = 0U;
    static float yaw_a = 0.0f;
    static float yaw_b = 0.0f;
    static u8    mid_ok = 0U;
    CarPIDState_t cs;
    float rel;

    if (state == 0U)
    {
        yaw_a = CarPID_GetYaw();
        mid_ok = 0U;

        if (CarPID_TurnAngleExtra(-180.0f, (s16)NAV_TURN_SPEED, 0.0f) != 0U)
        {
            state = 1U;
        }
        else
        {
            state = 2U;         /* turn could not start: grab without it */
        }
        return 0U;
    }

    if (state == 1U)
    {
        cs = CarPID_GetState();
        if (cs == CARPID_DONE)
        {
            yaw_b = CarPID_GetYaw();
            mid_ok = 1U;
            state = 2U;
        }
        else if ((cs == CARPID_TIMEOUT) || (cs == CARPID_ERROR) || (cs == CARPID_ABORTED))
        {
            state = 2U;
        }
        return 0U;
    }

    if (state == 2U)
    {
        if (Grab_Task(seq, actions, action_count) != 0U)
        {
            if (mid_ok != 0U)
            {
                rel = 0.5f * (yaw_a - yaw_b);
                if (CarPID_TurnAngleExtra(rel, (s16)NAV_TURN_SPEED, 0.0f) != 0U)
                {
                    state = 3U;
                    return 0U;
                }
            }
            state = 4U;
        }
        return 0U;
    }

    if (state == 3U)
    {
        cs = CarPID_GetState();
        if ((cs == CARPID_DONE) || (cs == CARPID_TIMEOUT) ||
            (cs == CARPID_ERROR) || (cs == CARPID_ABORTED))
        {
            state = 4U;
        }
        return 0U;
    }

    state = 0U;
    return 1U;
}
#endif

int main(void)
{
    u32 qr_baud;                /* 二维码模块识别到的波特率，0 = 没识别到 */
    u8  oled_ok;                /* 1 = OLED 有 I2C 应答 */
    u32 last_ui;                /* 上次刷屏的时间 */
    SeqParams_t seq;            /* 上电角度和步进速度，从【搬运物料参数】填入 */

    u8 action_count = g_action_count;

#if (!RAW_GRAB_TEST_ENABLE) && (!GRAB_PLACE_TEST_ENABLE) && NAV_DEMO_ENABLE
    u8 raw_fwd_state = 0U;      /* 原料区抓完后小段前进：0=未启动 1=前进中 */
#endif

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

    /* 底盘四个 ZDT X42S 闭环步进：一条 TTL 串口 USART6（PC6=TX / PC7=RX）。
       原来的 TB6612 PWM/方向脚和四个轮编码器都不再初始化了。 */
    WheelX_Init();
    Motion_Init();              /* CarPID 启动时会调用 Motion_Abort()，先初始化 */

#if WHEEL_DIR_TEST_ENABLE
    WheelX_DirectionTest();     /* 四轮一直正转：看方向；不返回 */
#endif

    /* X42S 两轴步进：TIM1 双通道脉冲 + DIR */
    Stepper_Init();

    /* 舵机：1 号 PD12、2 号 PD13 是 359° 舵机，3 号 PD14 是 180° 舵机。
       上电角度统一在 main() 开头的 seq.servoX_init_deg 里改。 */
    Servo_Init();
    Servo_SetAngle(SERVO_1, seq.servo1_init_deg);
    Servo_SetAngle(SERVO_2, seq.servo2_init_deg);
    Servo_SetAngle(SERVO_3, seq.servo3_init_deg);
#if WHEEL_UART_LOOP_TEST
    WheelX_LoopTest();          /* 串口回环：PC6-PC7 短接，不返回 */
#elif WHEEL_BENCH_TEST_ENABLE
    WheelX_BenchTest();         /* 台架自检：不返回；测完把这个开关改回 0 */
#endif

    /* 串口屏：USART1 PA9=TX -> 屏的 RX，PA10=RX <- 屏的 TX（专用） */
    USART1_Init(SCREEN_UART_BAUD);

    /* Radar: USART2 PD5=TX / PD6=RX, 115200 8N1. PD5/PD6 are free while
       STEPPER_DEMO_ENABLE == 0. Results are printed to the TJC screen. */
#if (RADAR_APP_ENABLE != 0)
    Radar_AppInit();
#endif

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
    if (s_qr_ok != 0U)
    {
        QR_SetMode(QR_MODE_AUTO);   /* 二维码模块设为连续扫描，到二维码位等待扫码 */
        delay_ms(100U);
    }
    s_qr_boot_tick = Tick_Get();
    USART1_SendTxt((s_qr_ok != 0U) ? "QR OK" : "QR FAIL");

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
    QR_ParseGroups("321+123+456+213");

    while (1)
    {
        /* IMU 姿态更新：CarPID 的 yaw 全靠这里推进 */
        IMU_Task();
#if (IMU_DEBUG_TXT != 0)
        {
            static u32  imu_dbg_tick = 0U;
            static char imu_dbg_line[128];

            if (Tick_Elapsed(imu_dbg_tick) >= 500U)
            {
                imu_dbg_tick = Tick_Get();
                sprintf(imu_dbg_line,
                        "IMU rdy=%u yaw=%d rx=%lu frm=%lu eul=%lu raw=%lu err=%lu\r\n",
                        (unsigned)IMU_IsReady(),
                        (int)IMU_GetYaw(),
                        (unsigned long)g_imu_uart_dbg.rx_bytes,
                        (unsigned long)g_imu_uart_dbg.frames,
                        (unsigned long)g_imu_uart_dbg.euler_frames,
                        (unsigned long)g_imu_uart_dbg.raw_frames,
                        (unsigned long)g_imu_uart_dbg.checksum_errors);
                USART1_SendTxt(imu_dbg_line);
            }
        }
#endif

        /* PID 运动状态机：内部按 10ms 一次控制，这里可以每圈都调 */
        CarPID_Task();
#if RAW_GRAB_TEST_ENABLE
        /* ===== 原料区抓取单项测试：不跑导航，K1 直接抓一轮 ===== */
        {
            static u8 s_grab_test_state = 0U;   /* 0=待机 1=抓取中 2=抓完等放置 3=放置中 4=全部完成 */

            QR_Task();
            WheelX_Task();       /* 底盘步进通信：视觉对位平移、抓完回正都要靠它 */
            MaixCAM_Task();

            if (s_grab_test_state == 1U)
            {
                if (Grab_Task(&seq, actions, action_count) != 0U)
                {
                    s_grab_test_state = 2U;
                }
            }
            else if (s_grab_test_state == 3U)
            {
                /* 抓完后按 K1 进入这里：不做圆环对位，直接跑放置+回收动作表 */
                if (Place_RunNoAlignTask(&seq) != 0U)
                {
                    Servo_SetAngle(SERVO_1, 68.0f);
                    Servo_SetAngle(SERVO_3, 90.0f);
                    s_grab_test_state = 4U;
                }
            }

            if (KEY_Scan(0) == WKUP_PRES)
            {
                if (s_grab_test_state == 1U)
                {
                    /* 抓取过程中按 K1：停车、停步进、清抓取状态 */
                    CarPID_Stop();
                    Stepper_Stop(STEPPER_AXIS_1);
                    Stepper_Stop(STEPPER_AXIS_2);
                    Grab_Reset();
                    if (s_ring_mode != 0U)
                    {
                        MaixCAM_SendString("RING_OFF\n");
                        s_ring_mode = 0U;
                    }
                    s_grab_test_state = 0U;
                }
                else if (s_grab_test_state == 2U)
                {
                    /* 抓完按 K1：不做圆环纠正，直接执行放置逻辑 */
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;
                    Stepper_Stop(STEPPER_AXIS_1);
                    Stepper_Stop(STEPPER_AXIS_2);
                    Place_Reset();
                    s_grab_test_state = 3U;
                }
                else if (s_grab_test_state == 3U)
                {
                    /* 放置过程中按 K1：停步进并复位 */
                    CarPID_Stop();
                    Stepper_Stop(STEPPER_AXIS_1);
                    Stepper_Stop(STEPPER_AXIS_2);
                    Place_Reset();
                    Grab_Reset();
                    s_grab_test_state = 0U;
                }
                else
                {
                    /* 待机 / 全部完成后再按 K1：从头重新抓一轮 */
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;
                    /* 按下按键就让摄像头立刻进入 ALL 识别/对位模式，
                       Grab_Task 下一拍还会发 SET<顺序>、ALL、GO 和 001_OK/002_OK */
                    MaixCAM_ClearTargetSwitched();
                    MaixCAM_SendString("ALL\n");
                    Stepper_Stop(STEPPER_AXIS_1);
                    Stepper_Stop(STEPPER_AXIS_2);
                    Place_Reset();
                    Grab_Reset();
                    s_grab_test_state = 1U;
                }
            }

            if ((Tick_Elapsed(last_ui) >= OLED_PERIOD_MS) &&
                (CarPID_GetState() != CARPID_RUNNING))
            {
                last_ui = Tick_Get();
                Oled_Show(0U);
                if (s_grab_test_state == 1U)
                {
                    Grab_ShowDebug();
                }
                else if (s_grab_test_state == 2U)
                {
                    OLED_IIC_ShowString(4, 1, "GRAB DONE K1:GO ");
                }
                else if (s_grab_test_state == 3U)
                {
                    OLED_IIC_ShowString(4, 1, "PLACE RUN       ");
                }
                else if (s_grab_test_state == 4U)
                {
                    OLED_IIC_ShowString(4, 1, "ALL DONE K1:GO  ");
                }
                else
                {
                    OLED_IIC_ShowString(4, 1, "K1: GRAB        ");
                }
            }

            IMU_SetStationary(((CarPID_GetState() == CARPID_RUNNING) ||
                               (s_grab_test_state == 1U) ||
                               (s_grab_test_state == 3U)) ? 0U : 1U);
            continue;
        }
#endif
#if (!RAW_GRAB_TEST_ENABLE) && GRAB_PLACE_TEST_ENABLE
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
            // s_place_servo2_deg = PLACE_SERVO2_DEG(s_test_place_idx);   /* 2号舵机原放置逻辑已停用 */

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
            // s_place_servo2_deg = PLACE_SERVO2_DEG(s_test_recover_idx);   /* 2号舵机原放置逻辑已停用 */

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


#if (!RAW_GRAB_TEST_ENABLE) && (!GRAB_PLACE_TEST_ENABLE)
#if NAV_DEMO_ENABLE
        /* ===== A* 导航：启停区 1 出发，K1 启动 / 中止 =====
           原料区抓取、粗加工区三圆对位已接入；扫码收到即刻放行，
           粗加工区取料 / 暂存区动作后续再接。 */
        QR_Task();
        WheelX_Task();           /* 底盘步进：解析位置回包、轮询位置 */
        MaixCAM_Task();
#if (RADAR_APP_ENABLE != 0)
        Radar_AppTask();         /* 雷达协议轮询（NAV 分支也要调，否则扫描请求没人处理） */
#endif
        Nav_Task();

        /* 2号雷达舵机防抖/防跑偏：不在雷达扫描流程时，定时强制回上电角 270°。
           即使舵机被干扰/机械晃动转偏，也会被拉回来。 */
        {
            static u32 s_servo2_hold_tick = 0U;

            if ((Nav_RadarScanActive() == 0U) &&
                (Tick_Elapsed(s_servo2_hold_tick) >= SERVO2_HOLD_PERIOD_MS))
            {
                s_servo2_hold_tick = Tick_Get();
                Servo_SetAngleForce(SERVO_2, GRAB_SERVO2_INIT_DEG);
            }
        }

        /* 过了二维码区之后持续让串口屏显示任务码（最高优先级）。 */
        if (Nav_IsPastQr() != 0U)
        {
            QR_TaskCodeShow();
        }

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
                s_place_skip_recover = Nav_ActionIsStore();  /* 暂存区只放不收 */

                /* 粗加工区和第一轮暂存区：让摄像头找三个圆；
                   第二轮暂存区圆被上一轮物料挡住，改发 MID2<数字>，
                   只找上一轮放在 2 号圆环上的那个物料来对位；
                   原料区抓物料时圆检测完全关掉，不占算力也不画多余的框 */
                if ((s_place_skip_recover != 0U) && (s_place_round != 0U))
                {
                    if ((s_ring_mode != 2U) || (Tick_Elapsed(s_ring_tick) >= 2000U))
                    {
                        char mid_cmd[8];
                        mid_cmd[0] = 'M';
                        mid_cmd[1] = 'I';
                        mid_cmd[2] = 'D';
                        mid_cmd[3] = '2';
                        mid_cmd[4] = Place_Store2MaterialDigit();
                        mid_cmd[5] = '\n';
                        mid_cmd[6] = '\0';
                        MaixCAM_SendString(mid_cmd);
                        s_ring_mode = 2U;
                        s_ring_tick = Tick_Get();
                    }
                }
                else if ((s_ring_mode == 0U) || (Tick_Elapsed(s_ring_tick) >= 2000U))
                {
                    MaixCAM_SendString("RING\n");
                    s_ring_mode = 1U;
                    s_ring_tick = Tick_Get();
                }
                if (Place_Task(&seq) != 0U)
                {
                    MaixCAM_SendString("RING_OFF\n");
                    s_ring_mode = 0U;

                    if (Nav_ActionIsStore() == 0U)
                    {
                        /* 粗加工区：放完+回收完，1 号舵机回 68 度、3 号舵机到 90 度再走 */
                        Servo_SetAngle(SERVO_1, 68.0f);
                        Servo_SetAngle(SERVO_3, 90.0f);
                    }
                    else
                    {
                        /* 暂存区：把机械臂摆回抓取前姿态（1 号 68、3 号 90、
                           2 号上电角），第二次到原料区就能跳过初始化直接对位 */
                        Servo_SetAngle(SERVO_1, 68.0f);
                        Servo_SetAngle(SERVO_3, 90.0f);
                        /* 2 号舵机只给雷达扫描用：这里不再下发角度，避免暂存区放完时动它 */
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
                /* 二维码区：串口屏最高优先级显示当前任务码并锁定，
                   不让障碍物方格/抓取调试信息覆盖。 */
                QR_TaskCodeShow();
                /* 二维码位：装了模块就等 QR_Task 扫到后 Nav_QrReady() 放行；
                   没装模块（NAV_QR_WAIT_ENABLE=0）直接放行，用默认任务码 */
#if (NAV_QR_WAIT_ENABLE == 0)
                Nav_QrReady();
#endif
            }
#if (RAW_MID_TURN_TEST != 0)
            else if (Nav_ActionIsRaw() != 0U)
            {
                if (RawMidTurn_Task(&seq, actions, action_count) != 0U)
                {
                    /* Raw stop heading is 0; the midpoint is nominal 90. */
                    Nav_SetHeading(90);
                    Nav_ActionDone();
                }
            }
#endif
            else
            {
                if (raw_fwd_state == 0U)
                {
                    if (Grab_Task(&seq, actions, action_count) != 0U)
                    {
                        s32 raw_fwd_mm = (s32)NAV_RAW_AFTER_GRAB_MM;

                        /* 抓取结束：通知摄像头停止识别并关闭补光灯 */
                        MaixCAM_SendString("RING_OFF\n");
                        s_ring_mode = 0U;
                        /* 串口屏在原料区显示过抓取调试信息，抓完恢复障碍方格显示 */
                        Radar_AppRedrawResult();

                        /* 对位时向前(向下)走太多 -> 不再前移，避免压线 */
                        if (s_grab_align_fwd_mm > (s32)NAV_RAW_SKIP_FWD_IF_ALIGN_MM)
                        {
                            raw_fwd_mm = 0;
                        }
                        /* 对位时向下超过 10mm 但不到 20mm：超过多少，抓完的 50mm 就少走多少 */
                        else if (s_grab_align_fwd_mm > (s32)NAV_RAW_ALIGN_TRIM_START_MM)
                        {
                            raw_fwd_mm -= (s_grab_align_fwd_mm - (s32)NAV_RAW_ALIGN_TRIM_START_MM);
                        }
                        /* 对位时向上(后退)走太多 -> 抓完向下多走一段 */
                        else if (s_grab_align_fwd_mm < -(s32)NAV_RAW_UP_EXTRA_THRESH_MM)
                        {
                            raw_fwd_mm += (s32)NAV_RAW_UP_EXTRA_FWD_MM;
                        }
                        /* 另一侧同理：对位向上超过 10mm 但不到 20mm，超过多少就多走多少 */
                        else if (s_grab_align_fwd_mm < -(s32)NAV_RAW_ALIGN_TRIM_START_MM)
                        {
                            raw_fwd_mm += ((-s_grab_align_fwd_mm) - (s32)NAV_RAW_ALIGN_TRIM_START_MM);
                        }

                        if (raw_fwd_mm > 0)
                        {
                            if (CarPID_DriveDistance(raw_fwd_mm,
                                                     (s16)NAV_RAW_AFTER_GRAB_SPEED) != 0U)
                            {
                                raw_fwd_state = 1U;
                            }
                            else
                            {
                                Nav_ActionDone();
                            }
                        }
                        else
                        {
                            Nav_ActionDone();
                        }
                    }
                }
                else
                {
                    /* 抓完后的小段前进走完，再交给导航继续下一站 */
                    if (CarPID_GetState() != CARPID_RUNNING)
                    {
                        raw_fwd_state = 0U;
                        Nav_ActionDone();
                    }
                }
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
                raw_fwd_state = 0U;
                Nav_SelectZone(NAV_ZONE_2);   /* PE1：从启停区 2 出发 */
#if (RADAR_APP_ENABLE != 0)
                Radar_AppSelectZone(2U);      /* 雷达也切到启停区2 */
#endif
                Nav_Start();
            }
            Nav_Show();
        }

        if (KEY_Scan(0) == WKUP_PRES)
        {
            if (Nav_IsRunning() != 0U)
            {
                Nav_Stop();
                raw_fwd_state = 0U;
                Stepper_Stop(STEPPER_AXIS_1);
                Stepper_Stop(STEPPER_AXIS_2);
                Place_Reset();
                Grab_Reset();
                /* 中止时不论之前在做什么识别，都让摄像头停识别并关灯 */
                MaixCAM_SendString("RING_OFF\n");
                s_ring_mode = 0U;
            }
            else if ((CarPID_YawReady() != 0U) &&
                     (IMU_IsCalibrating() == 0U) &&
                     (CarPID_GetState() != CARPID_RUNNING))
            {
                Grab_Reset();   /* 新的一轮：抓取流程从头开始，顺序用第一批 */
                Place_Reset();  /* 对位状态也从头开始 */
                s_place_round = 0U;
                raw_fwd_state = 0U;
                Nav_SelectZone(NAV_ZONE_1);   /* K1：从启停区 1 出发 */
#if (RADAR_APP_ENABLE != 0)
                Radar_AppSelectZone(1U);      /* 雷达切回启停区1 */
#endif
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

        /* Radar: non-blocking protocol poll, call often */
#if (RADAR_APP_ENABLE != 0)
        Radar_AppTask();
#endif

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
