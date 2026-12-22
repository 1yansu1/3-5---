#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

/* 全局可调参数：main.c / app_task.c / car_pid.c / nav_route.c / mecanum.c
   都包含这一份，调速度、PID、补偿、抓放和导航参数只改这里。
   分区：串口/屏幕、步进演示、抓取/放置测试、搬运参数、底盘 PID/转弯、
         导航、麦轮混控、抓取/放置对位。 */

/* 1 = 底盘台架自检：跳过 IMU/导航，上电四轮自动正转 1 秒、反转 1 秒，
   K1 再正转、PE1 再反转。只用来确认步进通信、接线和方向；测完改回 0。 */
/* 1 = 上电四轮一直正转，逐个看轮子方向；轮子必须架空，测完改回 0 */
#define WHEEL_DIR_TEST_ENABLE 0

#define WHEEL_BENCH_TEST_ENABLE 0

/* 1 = 串口回环自检：拔掉电机 R/T、PC6-PC7 短接后烧进去。
   D2 常亮 = STM32 串口收发正常；慢闪 = 板子这一侧有问题。测完改回 0。 */
#define WHEEL_UART_LOOP_TEST 0

/*============================ 串口参数 ============================*/
/* 串口屏：先试 115200；如果屏是出厂 9600，把 SCREEN_UART_BAUD 改回 9600U */
#define SCREEN_UART_BAUD    115200U   /* 先按 115200 试；如果屏是出厂 9600，改回 9600U */

/* MaixCAM2 视觉模块走 USART3（PD8=TX / PD9=RX），115200 8N1。
   必须和 E:\MAIXCAM2代码\2-1 Color_YOLO通信.py 里的 UART_BAUD 一致 */
#define MAIXCAM_BAUD        115200U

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

/* ===== 原料区抓取 / 放置单项测试 =====
   1 = 关闭 A* 导航全图：上电后在原料区，按 K1 执行一轮原料区抓取
       （视觉对位 + 三段抓取 + 抓完回正）；抓完后再按 K1 直接执行
       放置 + 回收动作表（不做三圆视觉对位）；全部完成后再按 K1 重新抓。
       动作进行中按 K1 中止并复位。测完改回 0。 */
#define RAW_GRAB_TEST_ENABLE    0
#define TEST_GRAB_SKIP_ALIGN   0       /* 0 = 抓取前必须做视觉对位；1 = 调试时才跳过 */
#define TEST_AFTER_GRAB_AXIS    STEPPER_AXIS_1
#define TEST_AFTER_GRAB_REVS    (0.0f)    /* 抓完额外回位先关掉；抓取动作表最后已有步进2 -2.0，需要额外转再改 */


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
/* 1 号步进是竖直上下运动，快了整车的反作用力和俯仰会把车架震起来。
   分两档速度：短行程（抓取/取放小段）用正常速度节省时间；
   大行程（>= GRAB_STEP1_LONG_REVS 圈，如放置/回收 3~4 圈）自动降速防抖车。
   2 号步进（水平/旋转）仍用上面的 12000。 */
#define GRAB_STEP1_FREQ_HZ       10000U  /* 1号步进短行程速度 */
#define GRAB_STEP1_FREQ_LONG_HZ  6000U   /* 1号步进大行程降速后的速度，震就再降到 5000/4000 */
#define GRAB_STEP1_LONG_REVS     2.0f    /* 行程 >= 这么多圈就按慢速走 */

/* 上电时三个舵机的初始角 */
#define GRAB_SERVO1_INIT_DEG    290.0f   /* 1 号舵机上电初始角 290°（PD12） */
#define GRAB_SERVO2_INIT_DEG    270.0f  /* 2 号舵机上电初始角 270°（PD13） */
#define GRAB_SERVO3_INIT_DEG    30.0f
/* 3 号舵机机械零位改到 15 度以后，夹紧动作统一按 15 度执行；
   动作表里原来的 0 度和 -10 度都会夹到 15 度，不用逐个改表。 */
#define GRAB_SERVO3_CLOSE_DEG   15.0f   /* 3 号舵机夹紧角度下限（机械零位 15 度） */

/* 视觉触发窗口：MaixCAM 目标中心进入这个范围才算到位
   （640x480 画面像素，原点在左上角） */
#define VISION_TARGET_X         300      /* 对位纠正目标 X（与摄像头 MATERIAL_ALIGN_TX 一致） */
#define VISION_TARGET_Y         300      /* 对位纠正目标 Y（与摄像头 MATERIAL_ALIGN_TY 一致） */
#define VISION_TOL_X            15       /* X 允许误差 ±15 像素 */
#define VISION_TOL_Y            10       /* Y 允许误差 ±10 像素 */

/* 每条舵机动作后等多久再执行下一条（ms），让舵机转到位；
   步进动作内部是阻塞的，转完才返回，不需要额外等 */
#define VISION_SERVO_GAP_FAST_MS 250U  /* 3号舵机只转 40~100 度，250ms 就到位 */
#define VISION_SERVO_GAP_MS     350U
/* 步进动作停稳后的额外等待，避免1号步进上下停住后的余振传到车架 */
#define GRAB_STEPPER_SETTLE_MS  150U

/* 动作表循环：前 4 下只跑一次，之后从第 5 下开始循环，共 3 轮 */
#define SEQ_PASS_COUNT          3U
#define SEQ_LOOP_START          4U      /* 0-based：第 5 下开始循环 */

/* 二维码数据在 OLED 第 4 行保持显示的时间（ms） */
#define QR_OLED_HOLD_MS         8000U

/* 1 = 主循环里启用搬运物料按键流程；0 = 不启用，K1 归小车 PID 状态机 */
#define GRAB_SEQ_ENABLE         0

/* 1 = A* 导航演示（启停区 1 出发，K1 启动）；0 = 原来的小车 PID 状态演示 */
#define NAV_DEMO_ENABLE         1

/* 1 = 只跑导航全图：到站不调用抓取/放置/扫码，也不等停站时间，直接下一站。
   用来单独验证底盘路线和转弯；机械臂/视觉不参与。测完改回 0。 */
#define NAV_SKIP_ACTIONS        0

/* 1 = 原料区测试：到原料区先转 180° 再抓，抓完转回 (A+B)/2；
   NAV_SKIP_ACTIONS=1 时也只放行原料区动作，其它动作仍跳过。 */
#define RAW_MID_TURN_TEST       0    /* 先关掉原料区中点实验，恢复原来的动作流程 */

/* 1 = 启用雷达例程；0 = 关闭（先跑全图，不接雷达） */
#define RADAR_APP_ENABLE        1

/* 1 = 没接屏幕时，USART1 PA9 每 500ms 打印 IMU 状态；接屏幕前改 0 */
#define IMU_DEBUG_TXT           0



/*==================== 底盘 PID / 转弯 / 速度（原 car_pid.h） ====================*/
/*===================== 控制周期 / 超时 =====================*/
#define CAR_PID_PERIOD_MS        10U      /* 控制周期，主循环里按这个节拍跑 */
#define CAR_PID_DT_MAX           0.05f    /* dt 上限：刷屏等阻塞后的补偿，防止微分爆炸 */
#define CAR_PID_TIMEOUT_MS       20000U   /* 定距超时 */
#define CAR_PID_TURN_TIMEOUT_MS  15000U   /* 定角超时 */

/*===================== 速度参数（对外单位 mm/s） =====================*/
#define CAR_PID_SPEED_MAX        900.0f   /* speed 参数上限；直行 700、转弯 400，纠偏留余量 */
#define CAR_PID_MIN_SPEED_MM_S   75.0f    /* 距离外环的最低前进速度，太低会推不动；75 收尾更快 */

/*===================== 横移标定 =====================*/
/* 麦轮纯横移时轮子行程和实际横向距离不是 1:1：辊子 45°，轮子走 1mm 实际只横移约 0.7mm。
   本车实测命令 300mm 约走 210mm，所以这里按 300/210 ≈ 1.43 放大补偿，
   让 CarPID_StrafeDistance(900) 实际横移接近 900mm。
   实测值不一样就改这个数；1.0f = 不补偿。 */
#define CAR_PID_STRAFE_GAIN      1.43f

/*===================== 软启动 / 直线横向纠偏 =====================*/
/* 起步时目标速度从最低速按这个加速度往上涨，单位 mm/s^2。
   一步给到巡航速度的话，四个轮子克服静摩擦的时间不一样，
   车头会先歪一下，这一段路就整体偏了。
   2600 约 0.25 秒从 60 加到 700；起步发窜就减到 2000，
   还是肉就加到 3200。 */
#define CAR_PID_ACCEL_MM_S2      2600.0f

/* 横向纠偏：把"车头歪过的角度 × 走过的距离"积分成横向偏移量，
   再反过来微调航向目标，让车不只是车头正，而是真的回到那条直线上。
   CAR_PID_CROSS_KP 的单位是【度/毫米】：横向偏 100mm，车头往回带 100*KP 度。
      给 0        = 关掉这个功能，只保持车头方向（原来的行为）
       0.04~0.10  = 常用范围，偏得多带得多，偏得少带得少
   CAR_PID_CROSS_MAX_DEG 是往回带的角度上限，防止异常时车头甩太多。
   【注意】它只能纠正"车头歪了造成的横向偏移"，
           纠正不了轮子打滑造成的整台车横着漂。 */
#define CAR_PID_CROSS_KP         0.03f    /* 车道纠偏增益，原 0.06 偏大，长直线会左右摆 */
#define CAR_PID_CROSS_MAX_DEG    4.0f     /* 纠偏最大转角，原 8 度太猛 */

/*===================== 定距参数 =====================*/
#define CAR_PID_STOP_MM          5.0f     /* 离目标还剩这么多 mm 就刹车收工 */
#define CAR_PID_SLOW_ZONE_MM     120.0f   /* 离目标这么近时 main.c 就别刷屏了 */

/*===================== 定角参数 =====================*/
/* 注意：默认 CAR_PID_TURN_USE_ENCODER = 1，下面这些旧速度环转弯参数
   不参与转弯；位置模式参数看后面的 CAR_PID_TURN_ENC_*。 */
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

/* 转弯补偿：正值 = 多转，负值 = 少转，单位度。
   每次转 90 度都少转 2 度，就填 -2.0；多转 2 度就填 +2.0。
   只对 |角度| > 10 度的正常导航转弯生效，小角度修正不补。
   如果 180 度多转的量差不多是 90 度的两倍，那是比例误差，
   改上面的 CAR_PID_YAW_SCALE 更合适。0 = 不补偿 */
#define CAR_PID_TURN_TRIM_DEG    +2.0f   /* 小角度多转 0.3 度，抵消“停在容差近边”的少量少转 */
/* 大角度转弯（>135 度，主要是 180 度）单独补偿，符号同上：正值 = 多转，负值 = 少转。
   实测 180 度偏多，填 -1.0 少转 1 度；还多就往 -1.5/-2.0 调，少转了就回 -0.5。 */
#define CAR_PID_TURN_TRIM_BIG_DEG  -1.8f

/*===================== yaw 方向 =====================*/
/* +1 = IMU 平放（Z 轴朝上），逆时针 yaw 增大；装反了就改成 -1。
   实车验证：车头往左偏时应该加速左轮把车头拉回来；之前取 -1 时
   反而加速右轮（越纠越偏、一直转），说明反馈符号反了，所以取 +1。 */
#define CAR_PID_YAW_SIGN         +1.0f

/* yaw 比例系数：如果实车每次转 90° 都固定多转/少转同一个比例，改这里。
   例如命令 90° 实际转了 92°：填 92.0f / 90.0f = 1.022。
   当前取 1.02（IMU 实测少报约 2%，转 180 度需要这个补偿）。
   如果 180 度还是多转，把 CAR_PID_TURN_TRIM_BIG_DEG 填 -0.5~-1.0（负值 = 少转）。 */
#define CAR_PID_YAW_SCALE        1.00f


/*===================== 轮速环（每个轮子一个） =====================*/
/* 输入：目标 mm/s 和编码器测出来的 mm/s；输出：PWM */
/* 注意：X42S 版本不使用下面这组轮速 PID（驱动器内部闭速度环），
   仅旧 TB6612 直流电机版本保留；当前调这些参数不会有轮速响应变化。 */
#define CAR_PID_WHEEL_KP         0.55f
#define CAR_PID_WHEEL_KI         1.10f
#define CAR_PID_WHEEL_KD         0.00f
#define CAR_PID_WHEEL_I_LIMIT    220.0f   /* 积分项最多贡献多少 PWM */
#define CAR_PID_WHEEL_FF         0.42f    /* 前馈：每 1 mm/s 目标给多少 PWM */
#define CAR_PID_SPEED_LPF        0.65f    /* 轮速低通系数，0~1，越小越平滑但越迟钝 */

/* 每个轮子的前馈微调系数，顺序和 MotorId_t 一致：{ 左上, 左下, 右下, 右上 }
   某个电机 / 减速箱阻力偏大、起步明显比别的轮子慢时，把它这一项加大一点
   （每次 0.02~0.05 地试，常见范围 1.00~1.15）：
      调大 -> 起步瞬间这个轮子多给一点 PWM，不用等速度环积分慢慢攒；
      调过头 -> 刚起步时会看到这个轮子先窜一下，PID 再把它拉回来。
   1.00 = 不补偿。四个电机完全一样就全填 1.00。 */
#define CAR_PID_WHEEL_FF_TRIM     { 1.00f, 1.08f, 1.00f, 1.00f }

/*===================== 距离外环 =====================*/
/* 输入：目标 mm 和已走 mm；输出：目标前进速度 mm/s */
#define CAR_PID_DIST_KP          1.50f
#define CAR_PID_DIST_KI          0.50f
#define CAR_PID_DIST_KD          0.00f
#define CAR_PID_DIST_I_LIMIT     120.0f   /* 积分项最多贡献多少 mm/s */

/*===================== 直行航向环 =====================*/
/* 输入：目标 yaw 和当前 yaw（度）；输出：左右差速 mm/s
   KI 从 3 提到 6：四个轮子天生有快有慢，车头会被慢慢带歪。
   光靠 KP 会留下一个固定的小角度误差（一直斜着走），要靠积分把它消掉。
   原来的 KI 太小，积分要攒好几秒才见效，3 米走到后半段才掰回来，
   看起来就是"PID 调了也没什么用"。 */
#define CAR_PID_YAW_KP           8.00f   /* 5 -> 8：轮子卡一下时拉回来快一点 */
#define CAR_PID_YAW_KI           2.00f   /* 1.5 -> 2.0：补稳态航向误差 */
#define CAR_PID_YAW_KD           0.00f   /* 0.8 -> 0：去掉微分，避免 IMU 一抖就抽一下 */
#define CAR_PID_YAW_I_LIMIT      50.0f    /* 限积分，防止长直线越积越大来回甩 */
#define CAR_PID_YAW_DEADBAND     0.6f    /* 1.0 -> 0.6：直行小偏差也修，避免一直往左偏 */
#define CAR_PID_YAW_W_MAX        100.0f  /* 50 -> 100：最大差速加大，救轮子卡顿 */

/* IMU 单次更新 yaw 跳太多（>这个角度）当成融合/数据毛刺，直接丢掉；
   正常转弯最快约 124 度/秒，10ms 才 1.2 度，15 度不可能是真的。 */
#define CAR_PID_YAW_MAX_STEP_DEG 15.0f

/* 直行航向修正的差速斜坡（mm/s^2）：0 = 不限制。
   300 表示从 0 加到 50mm/s 要 0.17 秒，避免车突然抽一下换方向。 */
#define CAR_PID_YAW_ACCEL_MM_S2  450.0f  /* 300 -> 450：大误差时更快建立差速 */

/* 直行航向微调（度）：正 = 往左，负 = 往右。
   如果直行总是固定往左偏，先试 -0.3 ~ -0.5；往右偏就取正。 */
#define CAR_PID_YAW_TRIM_DEG     0.0f

/* 直行目标航向的渐变速度（度/秒）：绝对航向有偏差时不要一步拽过去，
   让车头慢慢转回目标，避免长直线起步“偏一下”。0 = 不渐变。 */
#define CAR_PID_YAW_TARGET_RATE_DEG_S  2.0f

/* 被撞/打滑时航向误差会突然很大：先减速稳住方向，别一边高速一边抢方向 */
#define CAR_PID_RECOVER_DEG      8.0f    /* 航向误差超过它进入恢复模式 */
#define CAR_PID_RECOVER_MIN_K    0.35f   /* 恢复时速度最低降到巡航的这么多 */

/*===================== 原地转角度环 =====================*/
/* 输入：目标 yaw 和当前 yaw（度）；输出：左右差速 mm/s */
/* 注意：这组转弯 PID 只在 CAR_PID_TURN_USE_ENCODER=0（陀螺仪转弯）时生效；
   当前编码器位置模式转弯不经过 s_turn_pid。 */
#define CAR_PID_TURN_KP          7.00f
#define CAR_PID_TURN_KI          2.00f
#define CAR_PID_TURN_KD          0.80f
#define CAR_PID_TURN_I_LIMIT     150.0f

/*===================== 转弯融合：轮编码器 + 陀螺仪 =====================*/
/* 转弯时用四个步进电机的内部编码器算转角，再和 IMU yaw 加权。
   W = 0.0 ：纯陀螺仪
   W = 0.5 ：默认融合，两边各一半；步进闭环稳，轮式给快速反馈
   W = 1.0 ：纯轮编码器（不建议）
   首次装车先原地转 90 度，对比 CarPID_GetTurnWheelDeg() 和
   CarPID_GetYawRel()：
     - 两者同号且大小接近（差 5% 以内）最好；
     - 轮式明显偏大/偏小，调 CAR_PID_TURN_WHEEL_EFF_MM（实测有效半径）
     - 符号相反先查四轮方向（s_dir_fwd / s_pos_sign），
       驱动里已有保护：方向相反会自动退回纯陀螺仪。
   换轮子、改轮距后要重新标。 */
#define CAR_PID_TURN_FUSE_W         0.0f    /* 转弯快速模式不轮询轮编码器，先用纯陀螺仪 */

/* 原地转的有效半径：按实测标定，不再由轴距/轮距推算。
   理论几何值约 185mm，实测 187 少一点、189 多一点，取 188mm，剩下交给陀螺仪学习。
   少转继续加大，多转减小（1mm 约对应 90° 转 0.3°）。 */
#define CAR_PID_TURN_WHEELBASE_MM   200.0f  /* 前后轮距：前轮中心到后轮中心 mm */
#define CAR_PID_TURN_TRACK_MM       170.0f  /* 左右轮距：左轮中心到右轮中心 mm */
#define CAR_PID_TURN_WHEEL_EFF_MM   188.0f  /* 实测标定：少转加大，多转减小，1mm 约对应 90° 转 0.3° */

/*===================== 转弯：步进位置模式（编码器闭环） ====================*/
/* 1 = 转弯用四个步进的位置模式：按轮子弧长算固定脉冲，电机内部闭环走到位，
       每次转弯轮子的行程完全一样；陀螺仪只在最后做绝对角度复核和微调。
   0 = 回到原来的速度环 PID 转弯（保留作对比/应急）。 */
#define CAR_PID_TURN_USE_ENCODER     1

/* 1 = 用陀螺仪实测每次转角，自动学习弧长比例，修正下一次转弯。
       只改下一次的粗转弧长，不会转完再补转，仍然一次到位。
   0 = 不学习，只按有效半径开环转。 */
/* 注意：学习阈值 CAR_PID_TURN_ENC_LEARN_MIN_DEG=1000，90/180 都不会触发学习，
   当前所有转弯比例固定为上电初值，不会自动变化。 */
#define CAR_PID_TURN_ENC_GYRO_LEARN   1

/* 每次学习吃掉多少比例误差：0.3 = 每次修正 30%，收敛稳一点。 */
#define CAR_PID_TURN_ENC_LEARN_RATE   0.30f

/* 小于这个角度的转弯不参与陀螺仪学习；设 1000 = 全部关闭学习，比例固定。 */
#define CAR_PID_TURN_ENC_LEARN_MIN_DEG  1000.0f

/* 弧长比例初始值：普通转弯先多转 2%，180 大角度先少转约 2.1%；
   之后各自用陀螺仪学习，互不影响。 */
#define CAR_PID_TURN_ENC_SCALE_INIT      1.006f
#define CAR_PID_TURN_ENC_SCALE_BIG_INIT  0.972f

/* Emm 位置模式一圈的脉冲数：电机菜单细分 = 16 时是 3200。
   菜单里细分改过，这里必须跟着改，否则转角和脉冲对不上。 */
#define WHEEL_X_POS_PULSES_PER_REV   3200.0f

/* 位置模式加减速参数 0~255，越大加速越快。
   Emm 公式：每 1RPM 的加速时间 = (256-acc)*50us；
   220 -> 1.8ms/RPM，到 96RPM 约 0.17s，和原来的加速时间接近。 */
#define CAR_PID_TURN_ENC_ACC         230U

/* 粗转到位后静置多久再读陀螺仪（ms），等机构回弹停稳。 */

#define CAR_PID_TURN_ENC_SETTLE_MS   150U   /* 粗转停稳后等这么久再结束，避免余振带进下一段 */

/* ===== 转弯闭环：编码器前馈 + 陀螺仪 PD 修正 ===== */
/* 编码器位置模式先快速转大部分角度；停稳后 IMU 只修最后几度。
   目标角 = 转弯开始 yaw + 指令角，是相对角，和上电初始朝向无关；
   编码器比例每次上电固定、不做学习，所以重启后行为一致。
   修正环是外环：IMU yaw 误差 -> 差速 mm/s；X42S 内部速度环是内环。 */
#define CAR_PID_TURN_CLOSED_ENABLE       1    /* 1 = 编码器前馈 + IMU 闭环修正；0 = 只走编码器 */
#define CAR_PID_TURN_CLOSED_MIN_DEG      2.5f    /* 小于此角度不做 IMU 闭环，只用编码器前馈（原 5.0） */
#define CAR_PID_TURN_CLOSED_TOL_DEG      0.25f   /* 90° 收得更紧，减少最后停位误差 */
#define CAR_PID_TURN_CLOSED_BIAS_DEG     (0.0f)   /* 不加通用偏置，统一误差用陀螺仪比例校准 */
#define CAR_PID_TURN_CLOSED_BIAS_BIG_DEG (-0.5f)  /* 180°大角度补偿：负值=少转（实测180会多转零点几度，先补0.5°） */
#define CAR_PID_TURN_CW_EXTRA_DEG       2.7f    /* 顺时针转弯单独少转一点（负值=多转，正值=少转）；配合 IMU_GYRO_Z_SCALE 一起调 */
#define CAR_PID_TURN_CLOSED_MAX_ERR_DEG  12.0f   /* 30° 会放行 IMU 跳变，转弯偶发多转；收到 12°，正常编码器偏差仍能修 */
#define CAR_PID_TURN_CLOSED_RATE_TOL_DPS 4.0f    /* 更低角速度才算停稳 */
#define CAR_PID_TURN_CLOSED_W_MAX        60.0f   /* 修正时最大差速 mm/s */
#define CAR_PID_TURN_CLOSED_W_MIN        10.0f   /* 克服静摩擦的最小差速 mm/s */
#define CAR_PID_TURN_CLOSED_KP           4.00f   /* 每 1 度误差给多少 mm/s 差速 */
#define CAR_PID_TURN_CLOSED_KI           0.30f
#define CAR_PID_TURN_CLOSED_KD           0.50f
#define CAR_PID_TURN_CLOSED_I_LIMIT      20.0f
#define CAR_PID_TURN_CLOSED_MAX_MS       2000U   /* 单次修正最长时间 */
#define CAR_PID_TURN_CLOSED_SETTLE_MS    200U    /* 停稳确认加长到 200ms */
#define CAR_PID_TURN_CLOSED_MAX_ROUNDS   3U      /* 允许第 3 次微修 */
/* 闭环修正改位置模式小步：每次按误差比例补一点，停稳后再量，避免速度 PID 最小速度来回蹭 */
#define CAR_PID_TURN_CLOSED_POS_GAIN     0.85f   /* 每次修正误差的比例（0~1） */
#define CAR_PID_TURN_CLOSED_POS_SPEED    120.0f  /* 修正小步的位置模式速度 mm/s */




/* 位置模式走完判定：两次 0x36 位置回包的变化小于多少个 0.1 度单位。
   连续两次都小于这个值就认为轮子停稳（4 约等于 3.5 个位置脉冲）。 */
#define CAR_PID_TURN_ENC_DONE_UNITS  4




/*==================== 导航（原 nav_route.c） ====================*/
/*============================ 可调参数 ============================*/
/* 启停区 1：车中心放在 (2225, 175) mm，车头朝图左（场地角 180°）。
   如果实际摆放方向不一样，改 NAV_START_HEADING：
     0 = 图右，90 = 图下，180 = 图左，270 = 图上 */
#define NAV_START_CX            44U
#define NAV_START_CY            3U
#define NAV_START_HEADING       180U
/* 启停区1 起步斜走之后，原地逆时针转这个角度，用于雷达扫描（之后停止） */
#define NAV_ZONE1_SCAN_TURN_DEG 135
/* 雷达扫描流程（启停区1）：转 135° -> 舵机2 到 70° -> 扫描 -> 舵机2 回 270° -> 反转 45° 回到正常 90° 朝向 */
#define NAV_RADAR_SCAN_SERVO_DEG   70.0f
#define NAV_RADAR_STOW_SERVO_DEG   270.0f
#define NAV_RADAR_SERVO_WAIT_MS    500U    /* 舵机转到扫描/收回角度的等待时间 */
#define NAV_RADAR_SCAN_MS          10000U  /* 等待雷达扫描完成的超时时间(ms)，超时也收回舵机继续走 */
/* 雷达方格扫描换算到我们 48x48 地图后，每个障碍方格四周再扩的安全余量(mm)。
   默认 5x5 每格 480mm；100 既能离障碍远一点，又不会把旁边停靠点封掉。 */
#define NAV_RADAR_GRID_CLEAR_MM    100
/* 粗加工区放完/取完去暂存区，如果因为障碍物绕路导致第一段是朝上（现场向右）
   且后续有向下的小段被停靠点偏移补偿截短，第一段会少走一点；这里单独多补 25mm。 */
#define NAV_ROUGH_STORE_FIRST_EXTRA_MM  25
#define NAV_ZONE1_RETURN_TURN_DEG  45      /* 扫描完反向转回 45°，回到原本转 90° 的位置 */
/* 雷达扫描完这次反向 45° 转弯的单独补偿（单位：实际多转的角度，正值=多转）。
   现有顺时针通用补偿按比例套到 45° 上仍会让这次少转约 2.54°；
   实测 -0.05 略少、0.10 略多，取 0.03。 */
#define NAV_SCAN_RETURN_EXTRA_DEG  0.03f
/* 启停区2 雷达扫描流程：斜走 -> 逆时针转 45° -> 舵机2 到 70° 扫描 ->
   舵机2 回 270° -> 顺时针转 135°（回到朝上 270°，正好对着二维码方向） -> 去二维码 */
#define NAV_ZONE2_SCAN_TURN_DEG    45      /* 逆时针转角（度数，代码里做减法） */
#define NAV_ZONE2_RETURN_TURN_DEG  135     /* 扫描完顺时针转角（度数，代码里做加法） */
/* 启停区2这两脚转弯的单独补偿（单位：实际多转的角度，正值=多转，负值=少转） */
#define NAV_ZONE2_SCAN_EXTRA_DEG    0.0f
#define NAV_ZONE2_RETURN_EXTRA_DEG  -0.5f

#define NAV_LINE_SPEED          700     /* 直行速度 mm/s（原 550，四轮闭环步进可以跑快） */
/* 1 = 全程用横移/倒车代替 90 度转弯：车头保持当前任务角度，
       只有站点需要换任务角度时才原地转（主要是 180 度）。
   0 = 老逻辑：每一段先转到行进方向再走。 */
#define NAV_USE_STRAFE          0
/* 1 = 直行用开机绝对航向修正；0 = 只保持每段起步时的车头（只用相对角度） */
#define NAV_STRAIGHT_USE_ABS    0

#define NAV_STRAFE_SPEED        500   /* 横移速度 mm/s */
#define NAV_BACK_SPEED          500   /* 倒车速度 mm/s */
#define NAV_STRAFE_GAIN_PCT     100   /* 横移距离额外比例，100 = 不再额外缩放 */

/* 横移方向：1 = CarPID 正方向就是向右；实测反了就改 -1。 */
#define NAV_STRAFE_SIGN         (-1)

#define NAV_TURN_SPEED          500
#define NAV_TURN_180_TRIM_DEG   (0.0f)   /* 测试：关闭 180 路径末弯补偿 */
/* 二维码区 -> 原料区：第一段走完、转弯进入第二段（现场看往上去原料区）
   那一下 90° 转弯单独再少转一点（负值 = 少转）。 */
#define NAV_QR_RAW_2ND_TURN_TRIM_DEG (0.0f)
/* 第一轮暂存区 -> 原料区无绕路（先向上、再右转）时那一下 90° 转弯偏多，单独少转 0.7° */
#define NAV_STORE_RAW_TURN_TRIM_DEG (-0.7f)

/* 直线距离整体放大百分比：真车会打滑、实际走不到编码器算的距离，
   105 = 每段直线多走 5%。回启停区最后一段不加，免得顶墙。 */
#define NAV_DIST_GAIN_PCT       100   /* 2026-12-14 整体距离再放长，95 -> 100（栅格名义距离） */

/* ===== 直线距离按方向的比例补偿（与路径无关） =====
   NAV_DIST_GAIN_PCT 对所有直线段统一缩放；下面四个方向再单独微调，
   0=图右，1=图下，2=图左，3=图上。不管 A* 绕哪条路，每段直线都会生效。 */
#define NAV_DIR_GAIN_PCT_R      100
#define NAV_DIR_GAIN_PCT_D      100
#define NAV_DIR_GAIN_PCT_L      100
#define NAV_DIR_GAIN_PCT_U      100

/* ===== 停靠点位置补偿（与路径无关） =====
   每个停靠点相对【栅格中心】的绝对位置偏移，单位 mm：图右为 +x，图下为 +y。
   原来的分段补偿已换算到这里：不管 A* 从哪条路绕过来，最后都会把车
   修正到 栅格中心 + (off_x, off_y) 这个物理停靠点。
   启停区 2 出发时整条路线会再统一叠加 NAV_ZONE2_QR_EXTRA_MM 的 y 偏移。 */
#define NAV_OFF_QR_X            0
#define NAV_OFF_QR_Y            0
#define NAV_OFF_RAW1_X          (-50)
#define NAV_OFF_RAW1_Y          50
#define NAV_OFF_ROUGH1_X        (-50)
#define NAV_OFF_ROUGH1_Y        50
#define NAV_OFF_STORE1_X        (-120)
#define NAV_OFF_STORE1_Y        (-70)
#define NAV_OFF_RAW2_X          (-70)
#define NAV_OFF_RAW2_Y          50
#define NAV_OFF_ROUGH2_X        (-70)
#define NAV_OFF_ROUGH2_Y        50
#define NAV_OFF_STORE2_X        (-140)
#define NAV_OFF_STORE2_Y        (-70)
#define NAV_OFF_HOME_X          (-140)
#define NAV_OFF_HOME_Y          (-70)

/* 原料区抓完物料后，小车先沿当前车头方向向前再走一小段距离（mm） */
#define NAV_RAW_AFTER_GRAB_MM      50
#define NAV_RAW_AFTER_GRAB_SPEED   300
/* 原料区视觉对位时，如果车向前（现场看向下）净移动超过这个距离 mm，
   说明已经很靠前/靠近边界了，抓完就不再执行上面的前移，避免压线出局。 */
#define NAV_RAW_SKIP_FWD_IF_ALIGN_MM 20
/* 原料区视觉对位时如果车向上（后退方向）净移动超过这个距离 mm，
   抓完物料后向下（前进方向）额外多走 NAV_RAW_UP_EXTRA_FWD_MM。 */
#define NAV_RAW_UP_EXTRA_THRESH_MM   20
#define NAV_RAW_UP_EXTRA_FWD_MM      30
/* 对位位移超过 10mm 时开始按超出量微调抓完前移距离（10~20mm 之间线性扣减/增加） */
#define NAV_RAW_ALIGN_TRIM_START_MM  10

/* 起步先斜走一段（车头方向不变），然后照常走 A* 路线。
   NAV_START_DIAG_SIDE：0 = 车头左前方，1 = 车头右前方。 */
#define NAV_DIAG_SPEED          450     /* 斜走速度 mm/s */
#define NAV_START_DIAG_MM       250     /* 斜走距离 mm（落点格 40，二维码前不再向右挪） */
#define NAV_START_DIAG_SIDE     0U      /* 0 = 车头左前（图左下） */
#define NAV_TURN_TOL            2.0f    /* 差这么小就不再转 */
/* 转完再校验：控制器按“量到的 yaw”停，但刹车后车身可能还会滑一点，
   而且每次滑多少不一样。停稳后重新量一次，超过阈值就补一个小修正，
   避免带着偏差去走下一段（180 度转完接着走长直线时最明显）。
   停稳不用死等固定时间：每 100ms 采一次 yaw，变化小于 0.2° 就算停了，
   多数情况 120~240ms 就能往下走；还在滑就继续等，最多等 900ms。 */
#define NAV_TURN_VERIFY_GAP_MS      80U   /* 每次采样间隔 */
#define NAV_TURN_VERIFY_STILL_DEG   0.2f   /* 一次采样的 yaw 变化小于它算停稳 */
#define NAV_TURN_VERIFY_MAX_MS      400U   /* 等停稳最多等这么久 */
#define NAV_TURN_VERIFY_TOL_DEG     5.0f    /* 转完偏差 >2 度才补一次，只救打滑 */
#define NAV_TURN_VERIFY_MAX         6U     /* 最多补几次，防止来回蹭 */
#define NAV_TURN_VERIFY_SPEED       50     /* 导航复核修正也放慢，避免补一次又转过头 */

/* 只有大于这个角度的转弯才用陀螺仪绝对航向；
   设 1000 = 所有转弯都编码器主导，不用陀螺仪。 */
#define NAV_TURN_GYRO_MIN_DEG     1000.0f   /* 当前=1000：Nav 不做陀螺仪复核；转角闭环在 CarPID 内部完成 */
/* 绝对航向一致性门限：绝对目标和按模型该转的角度差超过它，
   就认为基准不可信，先把基准重新锚定到当前车头，不硬纠。 */
#define NAV_YAW_ANCHOR_TOL      15.0f

/* 直行开始时，绝对航向和当前车头差在这个范围内就保持当前车头，
   不猛拽方向；避免转弯小误差在长直线起步时“偏一下”。 */
#define NAV_STRAIGHT_YAW_DEADBAND_DEG  0.5f

/* 原料区抓完、第一次转向（通常是 90 度）单独补偿：
   负值 = 少转，正值 = 多转；只影响离开原料区这一次，其他转弯不变。 */
#define NAV_RAW_LEAVE_TRIM_DEG  (0.0f)   /* 已并入 NAV_CW_TURN_TRIM_DEG，这里保持 0 */
/* 原料区抓完那一脚转弯单独放慢：车上带着料、机械臂还伸着，重心靠前，
   转快了收不住容易冲过头。这里只改转速，不改角度。 */
/* 现在和其他转弯同速。之前放慢到 180，转弯时间变长，顺时针系统偏差
   累积更多，通用的 NAV_CW_TURN_TRIM_DEG 是按正常转速标定的，
   转速一慢就对不上，所以又变回多转。 */
#define NAV_TURN_SPEED_RAW_LEAVE 400

/* 启停区 2 出发后的第一脚转弯：方向和原料区那一脚一样（顺时针 90 度），
   这台车顺时针转弯会系统性多转，按原料区标定出来的 4.5 度补回来。
   负值 = 少转。只影响启停区 2 出发后的第一脚，其他转弯不变。 */
/* 顺时针转弯（场地角增大、yaw 减小）统一补偿：
   实测这台车顺时针转 90 度会多转约 4.5 度，逆时针正常。
   按角度比例补（90 度补 4.5，45 度补 2.25），只影响导航转弯。 */
#define NAV_CW_TURN_TRIM_DEG      (-4.75f)   /* 负值 = 少转；90 度按这个值补 */

/* 下面这两个原来的单点补偿保留为 0，由上面的通用补偿统一处理 */
#define NAV_ZONE2_FIRST_TRIM_DEG  (0.0f)

/* 启停区 2 出发的路线整体相对启停区 1 的 y 偏移：
   原来是在“启停区2→二维码第一段”补 150mm，现在改成叠加到所有停靠点的
   目标偏移上（图上方为正 = y 减 150mm），换路时也保持同一个物理位置。 */
#define NAV_ZONE2_QR_EXTRA_MM      150
/* 启停区2 最后一站（第二轮暂存区 -> 回启停区2）前两段单独补长：
   第一段代码方向向下(现场看向左) 补 LEFT，第二段代码向右(现场看向下) 补 DOWN。 */
#define NAV_ZONE2_HOME_LEFT_EXTRA_MM   50
#define NAV_ZONE2_HOME_DOWN_EXTRA_MM   50
#define NAV_ZONE2_CW_EXTRA_DEG     0.0f    /* 测试：关闭启停区2专属顺时针补偿 */

/* 每个点位默认停多久（ms）。原料区抓取 / 粗加工区对位会等动作完成，
   完成后 Nav_ActionDone() 跳过剩余等待；其余点位只按这个时间停车。 */
#define NAV_ACTION_PAUSE_MS     2500U
#define NAV_HOME_PAUSE_MS       800U

/* 终点用步进编码器回正车头时的转弯速度 mm/s */
#define NAV_HOME_FIX_SPEED      100
#define NAV_QR_WAIT_MS          4000U   /* 二维码位没扫到时最多等这么久，扫到立刻走 */
/* 1 = 二维码位等 QR_Task 扫到码（Nav_QrReady）再走；
   0 = 没装二维码模块时直接放行，使用上电默认任务码 321+123+312+213。 */
#define NAV_QR_WAIT_ENABLE      1

/*==================== 麦轮混控（原 mecanum.h） ====================*/
/*===================== 转向的倍率（百分比） =====================*/
/* 原地转觉得太快、甩得厉害就调小，觉得转不动就调大。100 = 1.0 倍 */
#define MECANUM_TURN_GAIN   100

/*===================== 混控归一化上限 =====================*/
/* vx/vy/w 是四轮合成前的目标值，超过上限按比例缩到 MIX_MAX（单位 mm/s）。
   原来 600 是给旧直流电机留的余量；现在四轮都是闭环步进，
   700 巡航时航向纠偏单轮能到 820，上限 900 仍有裕量。 */
#define MECANUM_MIX_MAX     900

/*==================== 抓取对位 / 放置对位（原 app_task.c） ====================*/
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
#define GRAB_ALIGN_YAW_TOL_DEG 1.2f    /* 对位期间车头偏离超过它就先转回原角度 */
#define GRAB_ALIGN_YAW_MAX_DEG 5.0f    /* 单次回正最大角度 */
#define GRAB_ALIGN_YAW_REANCHOR_DEG 8.0f /* 航向差超过它当作陀螺漂移/跳变，直接以当前车头为新基准不再猛转 */
#define GRAB_ALIGN_YAW_MAX_FIXES 3U    /* 一轮里最多原地回正几次，超了也重锚，防止追着漂移一直转 */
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
#define GRAB_REF_DWELL_MS      350U     /* 物块连续在紧窗口内这么久（按新帧计时），即使框抖动也判定停稳可抓；转盘转动不会在 ±12px 内停这么久 */
/* 1 = 对位完成后直接抓第一段，不再等 GO / T / 记录点（和 2-5 物料抓取一样）。
   0 = 原来的流程：发 GO，等摄像头回 T，再等物料回到记录点。 */
#define GRAB_FIRST_DIRECT       0

/* 1 = 抓取前还要物料连续 100ms 坐标变化不超过 GRAB_STILL_PX 才允许抓；
   0 = 坐标进窗口就抓。物块是静止的，用 1 防止移动/误识别直接触发。 */
#define GRAB_AT_REF_STILL       1

/* ---------- 粗加工区放置对位：三个带数字的圆（左=1，中=2，右=3） ---------- */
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

/* 自学习增益上限：避免几帧噪声把步长放大。 */
#define PLACE_GAIN_MAX          0.45f   /* 自学习增益上限（0.60 -> 0.45） */
#define PLACE_WAIT_TIMEOUT_MS   30000U  /* 凑不齐三个圆/摄像头重启：等它恢复，别急着退出对位 */
#define PLACE_STILL_PX          5       /* 圆坐标变化小于它算“没动”（像素） */
#define PLACE_STILL_MS          250U    /* 连续 250ms 不动才认为停稳 */
#define PLACE_TOTAL_TIMEOUT_MS  180000U /* 连续纠正直到对准：总超时只防跑飞 */
#define PLACE_ALIGN_FALLBACK_MS 12000U  /* 对位超过 12 秒仍未完成：中间圆环有效就直接进入放置，避免卡死不动作 */
#define PLACE_SERVO_GAP_FAST_MS 450U    /* 3号舵机动作的基础等待（ms） */
#define PLACE_SERVO_GAP_MS      700U    /* 1号舵机动作的基础等待（ms） */
/* 舵机每度额外等待（ms）：按实际转角追加等待时间，保证舵机停稳后才启动下一个电机，
   避免获取物料时舵机和步进同时动把物料碰掉；转得慢/抖就加大，想快就减小。 */
#define PLACE_SERVO_DEG_MS      3U
/* 步进电机动作完成后的稳定等待（ms）：等前一个步进完全停稳再启动下一个电机，
   避免获取物料时步进1和步进2切换太急同时动/抖动把物料碰掉。 */
#define PLACE_STEPPER_SETTLE_MS 200U
#define PLACE_TURN_DIR_INIT     (-1)    /* 倾角为正时先按这个方向转，反了自动翻 */
#define PLACE_Y_DIR_INIT        (-1)    /* 上下（画面 y）纠正方向：实车反了就改这里 */
// #define PLACE_SERVO2_FIRST_DEG  17.0f   /* 第 2/3 个放置的基准：17° */
// #define PLACE_SERVO2_STEP_DEG   90.0f   /* 之后每后一个 +90° */ 
// #define PLACE_SERVO2_START_DEG  13.0f   /* 第一个放置的：2号舵机 13°（原来 17°） */
// /* 第 idx 个圆环对应的 2 号舵机角度：idx=0 用 15°，之后仍是 17+90*idx（107、197） */
// #define PLACE_SERVO2_DEG(idx) \
//     (((idx) == 0U) ? PLACE_SERVO2_START_DEG : \
//      (PLACE_SERVO2_FIRST_DEG + PLACE_SERVO2_STEP_DEG * (float)(idx)))
/* 默认顺序 2 -> 3 -> 1；第一轮用二维码第 2 组、第二轮用第 4 组覆盖 */
#define PLACE_ORDER_COUNT  3U
#define GRAB_RETURN_SPEED      180     /* 抓取转回原角度速度 mm/s */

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
#define GRAB_RETURN_ENABLE      0

#endif
