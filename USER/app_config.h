#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

/* 全局可调参数集中文件：main.c / app_task.c / car_pid.c / nav_route.c / mecanum.c 共用。
   参数已按功能分类、相关参数挨着放；每个参数后面都有中文注释说明作用。
   目录：
     1.调试开关  2.串口/屏幕  3.旧状态机演示  4.步进电机  5.舵机
     6.原料区视觉对位抓取  7.抓取回正  8.放置三圆对位
     9.底盘PID通用  10.直行航向环  11.旧转弯/轮速  12.编码器转弯闭环
     13.麦轮混控
     14.导航-启停区/雷达  15.导航-速度/距离  16.导航-停靠点偏移
     17.导航-转弯补偿 ★  18.导航-绕路距离微调 ★  19.导航-原料区抓完前移
     20.导航-复核/停站/超时
   带 ★ 的两组是调试转弯/绕路时最常改的，直接去 17、18 分区。 */

/*============================ 1. 调试 / 功能开关 ============================*/
/* 调试开关平时保持 0，需要单项测试时才临时改 1。 */
#define WHEEL_DIR_TEST_ENABLE 0   /* 1=四轮逐个正转看方向（轮子架空） */
#define WHEEL_BENCH_TEST_ENABLE 0   /* 1=上电四轮正转1秒反转1秒台架自检 */
#define WHEEL_UART_LOOP_TEST 0   /* 1=串口回环自检（PC6-PC7短接） */
#define GRAB_PLACE_TEST_ENABLE  0   /* 1=抓取/放置单项测试，不跑A*导航 */
#define RAW_GRAB_TEST_ENABLE    0   /* 1=原料区抓取/放置单项测试 */
#define TEST_GRAB_SKIP_ALIGN   0       /* 0 = 抓取前必须做视觉对位；1 = 调试时才跳过 */
#define TEST_AFTER_GRAB_AXIS    STEPPER_AXIS_1   /* 抓完额外回位使用的步进轴 */
#define TEST_AFTER_GRAB_REVS    (0.0f)    /* 抓完额外回位先关掉；抓取动作表最后已有步进2 -2.0，需要额外转再改 */
#define GRAB_SEQ_ENABLE         0   /* 1=启用旧K1搬运按键流程 */
#define NAV_DEMO_ENABLE         1   /* 1=A*导航演示；0=旧PID状态机演示 */
#define NAV_SKIP_ACTIONS        0   /* 1=只跑路线，不做抓放/扫码动作 */
#define RAW_MID_TURN_TEST       0    /* 先关掉原料区中点实验，恢复原来的动作流程 */
#define RADAR_APP_ENABLE        1   /* 1=启用雷达避障 */
#define IMU_DEBUG_TXT           0   /* 1=USART1每500ms打印IMU状态 */
#define STEPPER_DEMO_ENABLE     0       /* 0 = 用下面的 K1 动作序列；1 = 原来的 X42S 步进演示 */
#define STEPPER_DEMO_FREQ_HZ    8000U   /* 初始脉冲频率，固定使用；堵转不再自动降速 */
#define STEPPER_DEMO_REVS_M1    2.5f    /* 轴1 每按一下转的圈数，1.0 = 1 圈 */
#define STEPPER_DEMO_REVS_M2    -1.5f    /* 轴2 每按一下转的圈数，1.0 = 1 圈 */
#define STEPPER_AUTO_CORRECT    0       /* 0 = 默认不自动补脉冲；1 = 误差稳定且≤10°时补一次 */

/*============================ 2. 串口 / 屏幕参数 ============================*/
#define SCREEN_UART_BAUD    115200U   /* 先按 115200 试；如果屏是出厂 9600，改回 9600U */
#define MAIXCAM_BAUD        115200U   /* MaixCAM2视觉模块串口波特率 */
#define OLED_PERIOD_MS     100U     /* 屏幕刷新间隔，单位 ms（10Hz；嫌快可以改 200 / 50） */
#define QR_OLED_HOLD_MS         8000U   /* 二维码内容在OLED保持显示时间ms */

/*============================ 3. 旧 PID 状态机演示（NAV_DEMO_ENABLE=0 时才用） ============================*/
#define TEST_DIST_MM       900     /* 状态 1 直行距离，单位 mm（900 = 0.9 米） */
#define S2_LINE_DIST_MM    900     /* 状态 2 直行距离，单位 mm */
#define TEST_SPEED_MM_S    350      /* 直行巡航速度，单位 mm/s，嫌快就改 250 */
#define SEQ_STEP_GAP_MS    400U     /* 一步走完停这么多毫秒再走下一步（0 = 不停，直接接上） */
#define DIAG_DIST_MM       251      /* 状态 1 斜走的距离，单位 mm（沿斜线走 251mm，约一个车轮周长） */
#define DIAG_SPEED_MM_S    200      /* 斜着走沿路线的速度上限，太快四个轮子会顶到 ±500 限幅 */
#define DIAG_SIDE_RIGHT    0        /* 0 = 向左前方斜走；想往右前方斜走就改成 1 */
#define TURN_ANGLE_DEG     (-90.0f) /* 状态 2 原地转的角度：负 = 顺时针，即向右转 90° */
#define TURN_SPEED_MM_S    200      /* 原地转的速度上限 */
#define SEQ_PASS_COUNT          3U   /* 旧动作表循环轮数 */
#define SEQ_LOOP_START          4U      /* 0-based：第 5 下开始循环 */

/*============================ 4. 搬运物料 - 步进电机速度/行程 ============================*/
#define GRAB_STEP_FREQ_HZ       20000U   /* 2号步进/通用脉冲频率Hz（15000→18000→20000，已到上限） */
#define GRAB_STEP1_FREQ_HZ       15000U  /* 1号步进短行程速度（11000→13000→15000） */
#define GRAB_STEP1_FREQ_UP_HZ    20000U  /* 1号步进上升速度（15000→18000→20000，已到上限） */
#define GRAB_STEP1_FREQ_LONG_HZ  7200U   /* 1号步进大行程降速后的速度，震就再降到 6000/5000 */
#define GRAB_STEP1_LONG_REVS     2.0f    /* 行程 >= 这么多圈就按慢速走 */
#define GRAB_STEPPER_SETTLE_MS  80U    /* 抓取步进动作停稳等待ms（150→100→80） */
#define PLACE_STEPPER_SETTLE_MS 80U    /* 放置步进动作停稳等待ms（200→120→80，缩短动作间隔） */

/*============================ 5. 搬运物料 - 舵机角度/缓动/等待 ============================*/
#define GRAB_SERVO1_INIT_DEG    290.0f   /* 1 号舵机上电初始角 290°（PD12） */
#define GRAB_SERVO2_INIT_DEG    270.0f  /* 2 号舵机上电初始角 270°（PD13） */
#define SERVO2_HOLD_PERIOD_MS   1000U   /* 2号舵机防跑偏：每隔这么久强制重发一次 GRAB_SERVO2_INIT_DEG(270°) */
#define GRAB_SERVO3_INIT_DEG    30.0f   /* 3号舵机上电初始角度 */
#define GRAB_SERVO3_CLOSE_DEG   15.0f   /* 3 号舵机夹紧角度下限（机械零位 15 度） */
#define GRAB_SERVO_SLEW_DPS     240.0f  /* 原料区舵机缓动最大角速度（度/秒，150→220→240），调小更柔更慢 */
#define VISION_SERVO_GAP_FAST_MS 150U  /* 3号舵机只转 40~100 度，150ms 就到位 */
#define VISION_SERVO_GAP_MS     180U   /* 舵机动作后普通等待ms（350→250→180） */
#define PLACE_SERVO_GAP_FAST_MS 220U    /* 3号舵机动作的基础等待（ms，450→300→220） */
#define PLACE_SERVO_GAP_MS      400U    /* 1号舵机动作的基础等待（ms，700→450→400） */
#define PLACE_SERVO_DEG_MS      1U   /* 放置舵机每度追加等待ms（3号舵机用，3→2→1） */
#define PLACE_BIG_SERVO1_DEG_MS 3U   /* 获取第1个物料/放回第1个槽位时1号舵机每度追加等待ms（大臂转200多度，等它到位再让步进1下降） */

/*============================ 6. 原料区视觉对位与抓取 ============================*/
#define VISION_TARGET_X         300      /* 对位纠正目标 X（与摄像头 MATERIAL_ALIGN_TX 一致） */
#define VISION_TARGET_Y         300      /* 对位纠正目标 Y（与摄像头 MATERIAL_ALIGN_TY 一致） */
#define VISION_TOL_X            15       /* X 允许误差 ±15 像素 */
#define VISION_TOL_Y            10       /* Y 允许误差 ±10 像素 */
#define GRAB_STILL_PX          7       /* 坐标变化小于它算“没动”（像素）；4 太严，识别框抖 5~6px 会永远判成在动 */
#define GRAB_STILL_MS          300U    /* 连续这么久、且期间有新的摄像头帧，没动 = 物料停稳；转盘是移动一会停一会，只能按静止物料纠正 */
#define GRAB_STILL_FAST_MS     100U    /* 已经确认停过一次后，后续每步只要 100ms 没动就够；转盘一帧跳 8~10px 仍会被挡住 */
#define GRAB_ALIGN_DEADBAND_X  7       /* 对准死区 X（像素）：|x - 目标| ≤7 才算对准 */
#define GRAB_ALIGN_DEADBAND_Y  5       /* 对准死区 Y（像素）：|y - 目标| ≤5 才算对准 */
#define GRAB_ALIGN_MM_PER_PX   0.30f   /* 1 像素约多少毫米：决定每步走多远，实车可微调 */
#define GRAB_ALIGN_MAX_STEP_MM 40      /* 单次修正最大步长 mm */
#define GRAB_ALIGN_MIN_STEP_MM 1       /* 单次修正最小步长 mm */
#define GRAB_ALIGN_SPEED       160     /* 修正时的速度 mm/s（慢一点更准） */
#define GRAB_ALIGN_SPEED_MIN   70      /* 小步长时的速度：步子越小走得越慢，别一窜一窜 */
#define GRAB_ALIGN_START_STILL_MS 150U  /* 对齐开始只需确认 150ms 没动，之后每步只查最新一帧 */
#define GRAB_ALIGN_STRAFE_PCT  50      /* 横移（画面 y，偏上/偏下）步长和速度缩放：太小会慢，太大会冲过头 */
#define GRAB_ALIGN_MAX_MOVES   10U     /* 最多修正这么多次，防止方向接反越走越远 */
#define GRAB_ALIGN_YAW_TOL_DEG 1.2f    /* 对位期间车头偏离超过它就先转回原角度 */
#define GRAB_ALIGN_YAW_MAX_DEG 5.0f    /* 单次回正最大角度 */
#define GRAB_ALIGN_YAW_REANCHOR_DEG 8.0f /* 航向差超过它当作陀螺漂移/跳变，直接以当前车头为新基准不再猛转 */
#define GRAB_ALIGN_YAW_MAX_FIXES 3U    /* 一轮里最多原地回正几次，超了也重锚，防止追着漂移一直转 */
#define GRAB_ALIGN_YAW_SPEED   100     /* 回正转速 mm/s（原地转） */
#define GRAB_ARM_SETTLE_MS     150U    /* 舵机动作完再等这么久，机械臂彻底到位才允许对位（400→250→150） */
#define GRAB_ALIGN_LOST_TOL    30      /* 丢目标时，最后一次误差小于它就算对准 */
#define GRAB_ALIGN_LOST_MS     1500U   /* 丢目标超过这么久：不再等，直接抓 */
#define GRAB_LOST_GRAB_ENABLE   0       /* 1 = 丢目标超时后按最后坐标盲抓（原逻辑）；0 = 一直等目标回来 */
#define GRAB_ARRIVE_TOL_PX     12      /* 水平方向回到对位记录点，±12 像素以内、停稳才开抓 */
#define GRAB_ARRIVE_TOL_Y_PX    8       /* 垂直方向回到对位记录点，±8 像素以内、停稳才开抓 */
#define GRAB_ARRIVE_TOL_SOFT_PX   35   /* 宽松抓取窗口：紧窗口进不去时用 */
#define GRAB_ARRIVE_TOL_SOFT_Y_PX 28   /* 宽松抓取窗口Y允许误差像素 */
#define GRAB_SOFT_GRAB_MS         700U /* 在宽松窗口稳定这么久还进不去紧窗口，就按宽松的抓 */
#define GRAB_GRAB_STILL_PX     12       /* 抓取前停稳判断的抖动容差，识别框本身会跳几个像素 */
#define GRAB_REF_DWELL_MS      250U     /* 物块连续在紧窗口内这么久（按新帧计时）才允许抓；转盘转动不会在 ±12px 内停这么久（350→250，配合提速） */
#define GRAB_FIRST_DIRECT       0   /* 1=对位后直接抓第一段，不等GO/T */
#define GRAB_AT_REF_STILL       1   /* 1=抓取前需连续100ms不动才允许抓 */

/*============================ 7. 原料区抓完回正（默认关闭） ============================*/
#define GRAB_RETURN_SPEED      180     /* 抓取转回原角度速度 mm/s */
#define GRAB_RETURN_TOL_DEG    0.5f    /* 偏差小于它就不转（度） */
#define GRAB_RETURN_MAX_DEG    2.0f   /* 回正最多纠正角度（度） */
#define GRAB_RETURN_ENABLE      0   /* 1=抓完按记录角度回正；0=关闭回正 */

/*============================ 8. 粗加工区 / 暂存区放置对位（三圆 + 第二轮暂存区） ============================*/
#define PLACE_TARGET_X          295     /* 圆环对位目标 x（与摄像头 RING_ALIGN_TX 一致） */
#define PLACE_TARGET_Y          260     /* 圆环对位目标 y（与摄像头 RING_ALIGN_TY 一致） */
#define PLACE_TOL_PX            1       /* x/y 对准允许误差，±1 像素内算到位 */
#define PLACE_TILT_TOL_DEG      1.2f    /* 三圆连线水平角容差，放宽避免一直转 */
#define PLACE_MM_PER_PX         0.15f   /* 像素 -> 毫米：再保守一点，避免一次走过头 */
#define PLACE_MM_PER_PX_X       0.22f   /* 水平方向单独给一点，仍比 y 灵敏 */
#define PLACE_STEP_MAX_MM_X     15      /* 水平方向单次最大步长 mm */
#define PLACE_STEP_MAX_MM       15      /* 单次平移最大步长 mm */
#define PLACE_STEP_MIN_MM       1       /* 单次平移最小步长 mm（2 -> 1，末段更细） */
#define PLACE_SPEED             45      /* 平移速度 mm/s（60 -> 45） */
#define PLACE_SPEED_MIN         35      /* 小步时最低速度 mm/s（50 -> 35） */
#define PLACE_TURN_GAIN         0.7f    /* 图像倾角 -> 车转角度的增益（1.0 -> 0.7） */
#define PLACE_TURN_MAX_DEG      3.0f    /* 单次最大转角（放大单次纠正幅度） */
#define PLACE_TURN_MIN_DEG      0.2f    /* 单次最小转角（0.3 -> 0.2） */
#define PLACE_TURN_SPEED        40      /* 原地转速度（60 -> 40） */
#define PLACE_MAX_MOVES         500U    /* 连续纠正直到对准：上限只防跑飞 */
#define PLACE_GAIN_MAX          0.45f   /* 自学习增益上限（0.60 -> 0.45） */
#define PLACE_WAIT_TIMEOUT_MS   30000U  /* 凑不齐三个圆/摄像头重启：等它恢复，别急着退出对位 */
#define PLACE_STILL_PX          5       /* 圆坐标变化小于它算“没动”（像素） */
#define PLACE_STILL_MS          250U    /* 连续 250ms 不动才认为停稳 */
#define PLACE_TOTAL_TIMEOUT_MS  180000U /* 连续纠正直到对准：总超时只防跑飞 */
#define PLACE_ALIGN_FALLBACK_MS 12000U  /* 对位超过 12 秒仍未完成：中间圆环有效就直接进入放置，避免卡死不动作 */
#define PLACE_TURN_DIR_INIT     (-1)    /* 倾角为正时先按这个方向转，反了自动翻 */
#define PLACE_Y_DIR_INIT        (-1)    /* 上下（画面 y）纠正方向：实车反了就改这里 */
#define PLACE_ORDER_COUNT  3U   /* 每轮放置/回收圆环数量 */

/*============================ 9. 底盘 PID - 控制周期 / 速度上限 / 定距 ============================*/
#define CAR_PID_PERIOD_MS        10U      /* 控制周期，主循环里按这个节拍跑 */
#define CAR_PID_DT_MAX           0.05f    /* dt 上限：刷屏等阻塞后的补偿，防止微分爆炸 */
#define CAR_PID_TIMEOUT_MS       20000U   /* 定距超时 */
#define CAR_PID_TURN_TIMEOUT_MS  15000U   /* 定角超时 */
#define CAR_PID_SPEED_MAX        900.0f   /* speed 参数上限；直行 900、转弯 600，纠偏留余量 */
#define CAR_PID_MIN_SPEED_MM_S   75.0f    /* 距离外环的最低前进速度，太低会推不动；75 收尾更快 */
#define CAR_PID_STRAFE_GAIN      1.43f   /* 横移速度标定系数 */
#define CAR_PID_ACCEL_MM_S2      2600.0f   /* 起步加速度上限mm/s^2 */
#define CAR_PID_CROSS_KP         0.03f    /* 车道纠偏增益，原 0.06 偏大，长直线会左右摆 */
#define CAR_PID_CROSS_MAX_DEG    4.0f     /* 纠偏最大转角，原 8 度太猛 */
#define CAR_PID_STOP_MM          5.0f     /* 离目标还剩这么多 mm 就刹车收工 */
#define CAR_PID_LONG_STRAIGHT_MM 1000.0f  /* 直行目标距离超过它算长直行：前段陀螺仪修正，后段四轮同速 */
#define CAR_PID_EQUAL_AFTER_MM   500.0f   /* 长直行先修正这么多 mm，之后四轮给相同速度目标（不再航向差速） */
#define CAR_PID_SLOW_ZONE_MM     120.0f   /* 离目标这么近时 main.c 就别刷屏了 */
#define CAR_PID_DIST_KP          1.50f   /* 距离环比例系数 */
#define CAR_PID_DIST_KI          0.50f   /* 距离环积分系数 */
#define CAR_PID_DIST_KD          0.00f   /* 距离环微分系数 */
#define CAR_PID_DIST_I_LIMIT     120.0f   /* 积分项最多贡献多少 mm/s */

/*============================ 10. 底盘 PID - yaw 方向 / 直行航向环 ============================*/
#define CAR_PID_YAW_SIGN         +1.0f   /* IMU yaw方向：+1或-1 */
#define CAR_PID_YAW_SCALE        1.00f   /* IMU yaw比例系数 */
#define CAR_PID_YAW_KP           8.00f   /* 5 -> 8：轮子卡一下时拉回来快一点 */
#define CAR_PID_YAW_KI           2.00f   /* 1.5 -> 2.0：补稳态航向误差 */
#define CAR_PID_YAW_KD           0.00f   /* 0.8 -> 0：去掉微分，避免 IMU 一抖就抽一下 */
#define CAR_PID_YAW_I_LIMIT      50.0f    /* 限积分，防止长直线越积越大来回甩 */
#define CAR_PID_YAW_DEADBAND     0.6f    /* 1.0 -> 0.6：直行小偏差也修，避免一直往左偏 */
#define CAR_PID_YAW_W_MAX        100.0f  /* 50 -> 100：最大差速加大，救轮子卡顿 */
#define CAR_PID_YAW_MAX_STEP_DEG 15.0f   /* 单周期航向修正最大角度 */
#define CAR_PID_YAW_ACCEL_MM_S2  450.0f  /* 300 -> 450：大误差时更快建立差速 */
#define CAR_PID_YAW_TRIM_DEG     0.0f   /* 直行航向固定偏置角度 */
#define CAR_PID_YAW_TARGET_RATE_DEG_S  2.0f   /* 航向目标渐变速度（度/秒），0=立即到位 */
#define CAR_PID_RECOVER_DEG      8.0f    /* 航向误差超过它进入恢复模式 */
#define CAR_PID_RECOVER_MIN_K    0.35f   /* 恢复时速度最低降到巡航的这么多 */

/*============================ 11. 底盘 PID - 旧陀螺仪转弯 / 轮速环（当前编码器转弯不用） ============================*/
#define CAR_PID_TURN_TOL_DEG     1.2f     /* 进入停稳判定的角度容差，速度不降 */
#define CAR_PID_TURN_RATE_TOL    1.2f     /* 停稳判定的角速度阈值（度/秒） */
#define CAR_PID_TURN_SLOW_DEG    30.0f    /* 目标 30 度内按 SLOW_W 限速，main.c 也不刷屏 */
#define CAR_PID_TURN_SLOW_W     130.0f   /* 目标 30 度内限速 mm/s；最后 8 度仍按 FINE_W 收尾 */
#define CAR_PID_TURN_DECEL_DEG   70.0f   /* 离目标这么多度就开始按比例收速，提前减速防冲过头 */
#define CAR_PID_TURN_FINE_DEG    8.0f    /* 最后 8 度用更低速慢慢靠 */
#define CAR_PID_TURN_FINE_W      70.0f    /* 最后 8 度的差速上限，保持速度 */
#define CAR_PID_TURN_ACCEL_MM_S2 1600.0f  /* 转弯差速指令加速斜坡 mm/s^2；0 = 不限制 */
#define CAR_PID_TURN_SETTLE_MS     300U   /* 到位后先主动刹住等这么久，再判断最终误差 */
#define CAR_PID_TURN_FINAL_TOL_DEG 0.4f   /* 停稳后的最终容差：0.25 -> 0.4，先压抖动 */
#define CAR_PID_TURN_MIN_ERR_DEG 0.4f      /* 误差大于这个角度才给最小速度，减少末端来回蹭 */
#define CAR_PID_TURN_MIN_W       40.0f    /* 接近目标的最小差速 mm/s */
#define CAR_PID_TURN_TRIM_DEG    +2.0f   /* 小角度多转 0.3 度，抵消“停在容差近边”的少量少转 */
#define CAR_PID_TURN_TRIM_BIG_DEG  -1.8f   /* 旧陀螺仪大角度转弯补偿（度） */
#define CAR_PID_TURN_KP          7.00f   /* 旧陀螺仪转弯PID-比例 */
#define CAR_PID_TURN_KI          2.00f   /* 旧陀螺仪转弯PID-积分 */
#define CAR_PID_TURN_KD          0.80f   /* 旧陀螺仪转弯PID-微分 */
#define CAR_PID_TURN_I_LIMIT     150.0f   /* 旧陀螺仪转弯PID积分限幅 */
#define CAR_PID_TURN_FUSE_W         0.0f    /* 转弯快速模式不轮询轮编码器，先用纯陀螺仪 */
#define CAR_PID_TURN_WHEELBASE_MM   200.0f  /* 前后轮距：前轮中心到后轮中心 mm */
#define CAR_PID_TURN_TRACK_MM       170.0f  /* 左右轮距：左轮中心到右轮中心 mm */
#define CAR_PID_TURN_WHEEL_EFF_MM   188.0f  /* 实测标定：少转加大，多转减小，1mm 约对应 90° 转 0.3° */
#define CAR_PID_WHEEL_KP         0.55f   /* 旧轮速环PID-比例（当前不用） */
#define CAR_PID_WHEEL_KI         1.10f   /* 旧轮速环PID-积分（当前不用） */
#define CAR_PID_WHEEL_KD         0.00f   /* 旧轮速环PID-微分（当前不用） */
#define CAR_PID_WHEEL_I_LIMIT    220.0f   /* 积分项最多贡献多少 PWM */
#define CAR_PID_WHEEL_FF         0.42f    /* 前馈：每 1 mm/s 目标给多少 PWM */
#define CAR_PID_SPEED_LPF        0.65f    /* 轮速低通系数，0~1，越小越平滑但越迟钝 */
#define CAR_PID_WHEEL_FF_TRIM     { 1.00f, 1.08f, 1.00f, 1.00f }   /* 四轮前馈比例微调数组（当前不用） */

/*============================ 12. 底盘转弯 - 编码器位置模式 + IMU 闭环修正 ============================*/
#define CAR_PID_TURN_USE_ENCODER     1   /* 1=转弯用编码器位置模式 */
#define CAR_PID_TURN_ENC_GYRO_LEARN   1   /* 1=允许陀螺仪学习弧长比例 */
#define CAR_PID_TURN_ENC_LEARN_RATE   0.30f   /* 每次学习修正比例（0~1） */
#define CAR_PID_TURN_ENC_LEARN_MIN_DEG  1000.0f   /* 小于此角不学习，1000=关闭学习 */
#define CAR_PID_TURN_ENC_SCALE_INIT      1.006f   /* 普通转弯弧长比例初值 */
#define CAR_PID_TURN_ENC_SCALE_BIG_INIT  0.972f   /* >135度大转弯弧长比例初值 */
#define WHEEL_X_POS_PULSES_PER_REV   3200.0f   /* 位置模式电机一圈脉冲数 */
#define CAR_PID_TURN_ENC_ACC         230U   /* 位置模式加减速0~255，越大越快 */
#define CAR_PID_TURN_ENC_SETTLE_MS   150U   /* 粗转停稳后等这么久再结束，避免余振带进下一段 */
#define CAR_PID_TURN_ENC_DONE_UNITS  4   /* 位置回包停稳判定阈值 */
#define CAR_PID_TURN_CLOSED_ENABLE       1    /* 1 = 编码器前馈 + IMU 闭环修正；0 = 只走编码器 */
#define CAR_PID_TURN_CLOSED_MIN_DEG      2.5f    /* 小于此角度不做 IMU 闭环，只用编码器前馈（原 5.0） */
#define CAR_PID_TURN_CLOSED_TOL_DEG      0.25f   /* 90° 收得更紧，减少最后停位误差 */
#define CAR_PID_TURN_CLOSED_MAX_ERR_DEG  12.0f   /* 30° 会放行 IMU 跳变，转弯偶发多转；收到 12°，正常编码器偏差仍能修 */
#define CAR_PID_TURN_CLOSED_BIAS_DEG     (0.0f)   /* 不加通用偏置，统一误差用陀螺仪比例校准 */
#define CAR_PID_TURN_CLOSED_BIAS_BIG_DEG (-0.5f)  /* 180°大角度补偿：负值=少转（实测180会多转零点几度，先补0.5°） */
#define CAR_PID_TURN_CW_EXTRA_DEG       2.7f    /* 顺时针转弯单独少转一点（负值=多转，正值=少转）；配合 IMU_GYRO_Z_SCALE 一起调 */
#define CAR_PID_TURN_CLOSED_RATE_TOL_DPS 4.0f    /* 更低角速度才算停稳 */
#define CAR_PID_TURN_CLOSED_W_MAX        60.0f   /* 修正时最大差速 mm/s */
#define CAR_PID_TURN_CLOSED_W_MIN        10.0f   /* 克服静摩擦的最小差速 mm/s */
#define CAR_PID_TURN_CLOSED_KP           4.00f   /* 每 1 度误差给多少 mm/s 差速 */
#define CAR_PID_TURN_CLOSED_KI           0.30f   /* 闭环微修PID-积分 */
#define CAR_PID_TURN_CLOSED_KD           0.50f   /* 闭环微修PID-微分 */
#define CAR_PID_TURN_CLOSED_I_LIMIT      20.0f   /* 闭环微修PID积分限幅 */
#define CAR_PID_TURN_CLOSED_MAX_MS       2000U   /* 单次修正最长时间 */
#define CAR_PID_TURN_CLOSED_SETTLE_MS    200U    /* 停稳确认加长到 200ms */
#define CAR_PID_TURN_CLOSED_MAX_ROUNDS   5U      /* 允许最多 5 次微修，收敛更充分 */
#define CAR_PID_TURN_CLOSED_POS_GAIN     0.85f   /* 每次修正误差的比例（0~1） */
#define CAR_PID_TURN_CLOSED_POS_SPEED    120.0f  /* 修正小步的位置模式速度 mm/s */

/*============================ 13. 麦轮混控 ============================*/
#define MECANUM_TURN_GAIN   100   /* 原地转向倍率百分比 */
#define MECANUM_MIX_MAX     900   /* 四轮混控归一化上限mm/s */

/*============================ 14. 导航 - 启停区 / 雷达扫描 / 起步斜走 ============================*/
#define NAV_START_CX            44U   /* 启停区1起步格x */
#define NAV_START_CY            3U   /* 启停区1起步格y */
#define NAV_START_HEADING       180U   /* 起步车头场地朝向：0右/90下/180左/270上 */
#define NAV_START_DIAG_MM       250     /* 斜走距离 mm（落点格 40，二维码前不再向右挪） */
#define NAV_START_DIAG_SIDE     0U      /* 0 = 车头左前（图左下） */
#define NAV_DIAG_SPEED          450     /* 斜走速度 mm/s */
#define NAV_ZONE1_SCAN_TURN_DEG 135   /* 区1斜走后逆时针转多少度去雷达扫描 */
#define NAV_ZONE1_RETURN_TURN_DEG  45      /* 扫描完反向转回 45°，回到原本转 90° 的位置 */
#define NAV_ZONE2_SCAN_TURN_DEG    45      /* 逆时针转角（度数，代码里做减法） */
#define NAV_ZONE2_RETURN_TURN_DEG  135     /* 扫描完顺时针转角（度数，代码里做加法） */
#define NAV_RADAR_SCAN_SERVO_DEG   70.0f   /* 雷达扫描位2号舵机角度 */
#define NAV_RADAR_STOW_SERVO_DEG   270.0f   /* 雷达收回位2号舵机角度 */
#define NAV_RADAR_SERVO_WAIT_MS    500U    /* 舵机转到扫描/收回角度的等待时间 */
#define NAV_RADAR_SCAN_MS          10000U  /* 等待雷达扫描完成的超时时间(ms)，超时也收回舵机继续走 */
#define NAV_RADAR_GRID_CLEAR_MM    100   /* 雷达障碍格外扩安全余量mm */

/*============================ 15. 导航 - 速度 / 距离 / 横移 / 倒车 ============================*/
#define NAV_LINE_SPEED          900     /* 直行速度 mm/s（550→700→800→900） */
#define NAV_TURN_SPEED          600   /* 普通导航原地转弯速度mm/s */
#define NAV_TURN_SPEED_RAW_LEAVE 500   /* 原料区抓完第一脚转弯速度mm/s */
#define NAV_STRAFE_SPEED        500   /* 横移速度 mm/s */
#define NAV_BACK_SPEED          500   /* 倒车速度 mm/s */
#define NAV_STRAFE_GAIN_PCT     100   /* 横移距离额外比例，100 = 不再额外缩放 */
#define NAV_STRAFE_SIGN         (-1)   /* 横移方向：+1/-1，实测取-1 */
#define NAV_USE_STRAFE          0   /* 1=用横移/倒车代替90度转弯 */
#define NAV_STRAIGHT_USE_ABS    0   /* 1=直行用开机绝对航向修正；0=只保持每段起步时的车头 */
#define NAV_DIST_GAIN_PCT       100   /* 2026-12-14 整体距离再放长，95 -> 100（栅格名义距离） */
#define NAV_DIR_GAIN_PCT_R      100   /* 图右方向直行距离增益% */
#define NAV_DIR_GAIN_PCT_D      100   /* 图下方向直行距离增益% */
#define NAV_DIR_GAIN_PCT_L      100   /* 图左方向直行距离增益% */
#define NAV_DIR_GAIN_PCT_U      100   /* 图上方向直行距离增益% */

/*============================ 16. 导航 - 停靠点位置偏移（mm，图右为 +x，图下为 +y） ============================*/
#define NAV_OFF_QR_X            0   /* 二维码停靠点X偏移mm */
#define NAV_OFF_QR_Y            0   /* 二维码停靠点Y偏移mm */
#define NAV_OFF_RAW1_X          (-50)   /* 第1次原料区停靠点X偏移mm */
#define NAV_OFF_RAW1_Y          50   /* 第1次原料区停靠点Y偏移mm */
#define NAV_OFF_ROUGH1_X        (-50)   /* 第1次粗加工区停靠点X偏移mm */
#define NAV_OFF_ROUGH1_Y        50   /* 第1次粗加工区停靠点Y偏移mm */
#define NAV_OFF_STORE1_X        (-120)   /* 第1次暂存区停靠点X偏移mm */
#define NAV_OFF_STORE1_Y        (-70)   /* 第1次暂存区停靠点Y偏移mm */
#define NAV_OFF_RAW2_X          (-70)   /* 第2次原料区停靠点X偏移mm */
#define NAV_OFF_RAW2_Y          50   /* 第2次原料区停靠点Y偏移mm */
#define NAV_OFF_ROUGH2_X        (-70)   /* 第2次粗加工区停靠点X偏移mm */
#define NAV_OFF_ROUGH2_Y        50   /* 第2次粗加工区停靠点Y偏移mm */
#define NAV_OFF_STORE2_X        (-140)   /* 第2次暂存区停靠点X偏移mm */
#define NAV_OFF_STORE2_Y        (-70)   /* 第2次暂存区停靠点Y偏移mm */
#define NAV_OFF_HOME_X          (-140)   /* 回启停区终点X偏移mm */
#define NAV_OFF_HOME_Y          (-70)   /* 回启停区终点Y偏移mm */
#define NAV_ZONE2_QR_EXTRA_MM      150   /* 启停区2整条路线Y偏移追加mm */

/*============================ 17. 导航 - 转弯角度补偿（负值 = 少转；调试转弯最常改这里） ============================*/
#define NAV_CW_TURN_TRIM_DEG      (-4.75f)   /* 负值 = 少转；90 度按这个值补 */
#define NAV_ZONE2_CW_EXTRA_DEG     0.0f    /* 测试：关闭启停区2专属顺时针补偿 */
#define NAV_RAW_LEAVE_TRIM_DEG  (-0.7f)   /* 原料区抓完第一脚转弯补偿（负值=少转） */
#define NAV_RAW_ROUGH_DETOUR_TURN_TRIM_DEG (-0.7f)  /* 原料区->粗加工区绕12号障碍：向下走完第一脚转弯少转0.7° */
#define NAV_STORE_RAW_TURN_TRIM_DEG (-0.7f)   /* 暂存区->原料区无绕路转弯补偿（度，负=少转） */
#define NAV_QR_RAW_2ND_TURN_TRIM_DEG (0.0f)   /* 二维码->原料区第二段转弯补偿（度，负=少转） */
#define NAV_ZONE2_FIRST_TRIM_DEG  (0.0f)   /* 启停区2出发第一脚转弯补偿（度） */
#define NAV_TURN_180_TRIM_DEG   (0.0f)   /* 测试：关闭 180 路径末弯补偿 */
#define NAV_SCAN_RETURN_EXTRA_DEG  0.03f   /* 区1扫描后回转45度补偿（度，正=多转） */
#define NAV_ZONE2_SCAN_EXTRA_DEG    0.0f   /* 区2扫描前45度转弯补偿（度） */
#define NAV_ZONE2_RETURN_EXTRA_DEG  -0.5f   /* 区2扫描后135度转弯补偿（度，负=少转） */

/*============================ 18. 导航 - 绕路 / 分段距离微调（mm，调试绕路最常改这里） ============================*/
#define NAV_ROUGH_STORE_FIRST_EXTRA_MM  25   /* 粗加工->暂存绕路第一段额外长度mm */
#define NAV_ROUGH_STORE2_FIRST_EXTRA_MM 15   /* 第二轮粗加工->暂存绕路第一段（现场向右）再额外补的长度mm（在通用25mm基础上再加） */
#define NAV_RAW_ROUGH_LEFT_EXTRA_MM     30   /* 原料区->粗加工区绕12号障碍：中间左段额外长度mm */
#define NAV_ZONE2_HOME_LEFT_EXTRA_MM   50   /* 区2回启停区第一段额外长度mm */
#define NAV_ZONE2_HOME_DOWN_EXTRA_MM   50   /* 区2回启停区第二段额外长度mm */

/*============================ 19. 导航 - 原料区抓完前移 / 对位位移微调 ============================*/
#define NAV_RAW_AFTER_GRAB_MM      45   /* 原料抓完向前的基准前移距离mm（50→40→45） */
#define NAV_RAW_AFTER_GRAB_SPEED   300   /* 原料抓完前移速度mm/s */
#define NAV_RAW_SKIP_FWD_IF_ALIGN_MM 20   /* 对位前移超过此值，抓完不再前移 */
#define NAV_RAW_UP_EXTRA_THRESH_MM   20   /* 对位后退超过此值，抓完额外前移 */
#define NAV_RAW_UP_EXTRA_FWD_MM      25   /* 对位后退过多时额外前移距离mm（30→25） */
#define NAV_RAW_ALIGN_TRIM_START_MM  10   /* 对位位移超过此值开始线性增减前移mm */

/*============================ 20. 导航 - 转弯复核 / 停站 / 超时 ============================*/
#define NAV_TURN_TOL            2.0f    /* 差这么小就不再转 */
#define NAV_TURN_GYRO_MIN_DEG     1000.0f   /* 当前=1000：Nav 不做陀螺仪复核；转角闭环在 CarPID 内部完成 */
#define NAV_YAW_ANCHOR_TOL      15.0f   /* 绝对航向与基准差超过它则重新锚定（度） */
#define NAV_STRAIGHT_YAW_DEADBAND_DEG  0.5f   /* 直行起步航向小偏差死区（度） */
#define NAV_TURN_VERIFY_GAP_MS      80U   /* 每次采样间隔 */
#define NAV_TURN_VERIFY_STILL_DEG   0.2f   /* 一次采样的 yaw 变化小于它算停稳 */
#define NAV_TURN_VERIFY_MAX_MS      400U   /* 等停稳最多等这么久 */
#define NAV_TURN_VERIFY_TOL_DEG     5.0f    /* 转完偏差 >2 度才补一次，只救打滑 */
#define NAV_TURN_VERIFY_MAX         6U     /* 最多补几次，防止来回蹭 */
#define NAV_TURN_VERIFY_SPEED       50     /* 导航复核修正也放慢，避免补一次又转过头 */
#define NAV_ACTION_PAUSE_MS     2500U   /* 普通站点停站时间ms */
#define NAV_HOME_PAUSE_MS       800U   /* 回启停区停站时间ms */
#define NAV_HOME_FIX_SPEED      100   /* 终点回正车头速度mm/s */
#define NAV_QR_WAIT_MS          4000U   /* 二维码位没扫到时最多等这么久，扫到立刻走 */
#define NAV_QR_WAIT_ENABLE      1   /* 1=二维码位等扫码；0=直接放行用默认码 */

/* 旧放置 2 号舵机角度公式（已注释保留） */
// #define PLACE_SERVO2_FIRST_DEG  17.0f   /* 第 2/3 个放置的基准：17° */
// #define PLACE_SERVO2_STEP_DEG   90.0f   /* 之后每后一个 +90° */ 
// #define PLACE_SERVO2_START_DEG  13.0f   /* 第一个放置的：2号舵机 13°（原来 17°） */
// #define PLACE_SERVO2_DEG(idx) \
//     (((idx) == 0U) ? PLACE_SERVO2_START_DEG : \
//      (PLACE_SERVO2_FIRST_DEG + PLACE_SERVO2_STEP_DEG * (float)(idx)))

#endif
