#ifndef __CAR_PID_H
#define __CAR_PID_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 麦轮小车 PID 运动控制：直线 / 定距 / 定角度
//
// 和 HARDWARE/MECANUM/mecanum_move.c 的区别：
//   mecanum_move.c  按圈数走，四个轮子各自闭环，但没有速度环和航向环；
//   本文件          轮速 PID（四个轮子各一个）+ 航向 PID + 距离/角度外环。
//   两套不要同时启动：CarPID_Start() 内部会先 Motion_Abort()；main.c 按键
//   切动作时也会先 CarPID_Stop()。自己写调用的时候也照这个规矩来。
//
// 【五个动作函数】
//   CarPID_DriveDistance(mm, speed)   直着走 mm 毫米（正 = 前进，负 = 后退）
//   CarPID_DriveDiagonal(mm, speed, right)  45° 斜着走 mm 毫米（车头不转）
//   CarPID_StrafeDistance(mm, speed)  向右（正）/ 向左（负）横移 mm 毫米（车头不转）
//   CarPID_TurnAngle(yaw_deg, speed)  原地转 yaw_deg 度
//                                     【逆时针为正，顺时针为负】
//   CarPID_TurnToYaw(yaw_deg, speed)  转到绝对航向 yaw_deg（自动走最近的方向）
//
//   speed 的单位是【毫米/秒】，是轮子线速度的上限，不是 PWM。
//   建议直行 200~400，原地转 200~350。给 0 或者超过上限会返回 0。
//
//   五个函数都是【非阻塞】的，立刻就返回：
//       1 = 已经启动
//       0 = 被拒绝（上一次动作还没跑完 / 参数不合法 / 陀螺还没准备好）
//   真正的控制在大约 10ms 一次的主循环状态机里，必须反复调 CarPID_Task()。
//
// 【必须配合的主循环】
//       CarPID_Init();          // 上电一次，放在 IMU_Init() 之后
//
//       while (1)
//       {
//           CarPID_Task();      // 【必须反复调】10ms 一次控制周期
//
//           if (CarPID_GetState() == CARPID_DONE)
//           {
//               ...
//           }
//       }
//
//   中途想停：CarPID_Stop()，立刻刹车，状态变 CARPID_ABORTED。
//
// 【控制结构】
//   直行：
//       距离外环 PID（四个轮子平均里程 -> 目标前进速度）
//         + 航向 PID（IMU yaw -> 左右差速，把车头掰回起始方向）
//         + 四个轮子的速度 PID（编码器算出的 mm/s -> PWM）
//   原地转：
//       角度 PID（IMU yaw -> 左右差速）
//         + 四个轮子的速度 PID（编码器算出的 mm/s -> PWM）
//
// 【为什么能走直线】
//   只让四个轮子速度一样，地面摩擦、电机差异还是会让车慢慢歪。
//   航向 PID 拿 IMU 的 yaw 当反馈，全程把车头拉回起始方向，所以是
//   "一路走直线"，不是走到终点才歪回来。
//   没装 IMU 也能直行（只有四个轮子的速度环），但不会纠正车头方向；
//   原地转必须要有 IMU，没准备好时 CarPID_TurnAngle() 直接返回 0。
//
// 【yaw 的正方向 —— 很重要】
//   新 IMU 模块平放（Z 轴朝上）时，模块输出的 yaw 逆时针增加。
//   本文件对外统一按【逆时针为正、顺时针为负】：
//       CarPID_TurnAngle(+90, speed)   逆时针转 90 度
//       CarPID_TurnAngle(-90, speed)   顺时针转 90 度
//   如果模块装反了（Z 轴朝下）或者实测方向相反，把下面的
//   CAR_PID_YAW_SIGN 改成 -1.0f 就行，对外接口不用动。
//   验证方法：看 OLED 第 1 行是不是 IMU OK，用手把车【逆时针】转一下，
//   第 3 行的 YAW 应该变大；如果变小，就把 CAR_PID_YAW_SIGN 改成 -1.0f。
//
// 【调参入口都在下面这一段宏里】
//   直线画龙（左右摆）     -> 减小 CAR_PID_YAW_KP，或减小 CAR_PID_YAW_KD
//   车头回正很慢           -> 增大 CAR_PID_YAW_KP
//   车头一直有微小偏差     -> 适当增大 CAR_PID_YAW_KI
//   轮子嗡嗡抖 / 来回抽    -> 减小 CAR_PID_WHEEL_KP，或把 LPF 调小
//   到点停不住、冲过头     -> 减小 CAR_PID_MIN_SPEED_MM_S、CAR_PID_STOP_MM
//   离目标还远就没力气     -> 增大 CAR_PID_DIST_KP 或 CAR_PID_WHEEL_FF
//   起步 / 换段时车头先歪一下 -> 减小 CAR_PID_ACCEL_MM_S2（起步更柔和）
//   整条路线整体偏到一边   -> 增大 CAR_PID_CROSS_KP（先从 0.04~0.10 试）
//   路线左右来回摆         -> 减小 CAR_PID_CROSS_KP 或 CAR_PID_YAW_KP
//   原地转超调、来回摆     -> 减小 CAR_PID_TURN_KP，增大 CAR_PID_TURN_KD
//   原地转最后差几度不动   -> 增大 CAR_PID_TURN_MIN_W 或 CAR_PID_TURN_KI
//   刚起步就冲一下         -> 减小 CAR_PID_WHEEL_FF（前馈给大了）
//   轮速环跟不上、软绵绵   -> 增大 CAR_PID_WHEEL_KP，再适当加 KI
//////////////////////////////////////////////////////////////////////////////////

/*===================== 控制周期 / 超时 =====================*/
#define CAR_PID_PERIOD_MS        10U      /* 控制周期，主循环里按这个节拍跑 */
#define CAR_PID_DT_MAX           0.05f    /* dt 上限：刷屏等阻塞后的补偿，防止微分爆炸 */
#define CAR_PID_TIMEOUT_MS       20000U   /* 定距超时 */
#define CAR_PID_TURN_TIMEOUT_MS  15000U   /* 定角超时 */

/*===================== 速度参数（对外单位 mm/s） =====================*/
#define CAR_PID_SPEED_MAX        600.0f   /* speed 参数上限（巡航 550 要留余量） */
#define CAR_PID_MIN_SPEED_MM_S   60.0f    /* 距离外环的最低前进速度，太低会推不动 */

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
   1800 约 0.16 秒从 60 加到 350；觉得起步太肉就加到 3000，
   觉得起步还是窜就减到 1000。 */
#define CAR_PID_ACCEL_MM_S2      1800.0f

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
#define CAR_PID_TURN_TOL_DEG     2.0f     /* 角度误差小于它，且角速度够小，就算到位 */
#define CAR_PID_TURN_RATE_TOL    2.0f    /* 到位判定的角速度阈值，度/秒 */
#define CAR_PID_TURN_SLOW_DEG    30.0f    /* 离目标这么近时 main.c 就别刷屏了 */
#define CAR_PID_TURN_SLOW_W     80.0f   /* 目标 30 度内限速 mm/s，太小最后一段太慢 */
#define CAR_PID_TURN_DECEL_DEG   70.0f   /* 离目标这么多度就开始按比例收速，提前减速防冲过头 */
#define CAR_PID_TURN_FINE_DEG    8.0f    /* 最后 8 度用更低速慢慢靠 */
#define CAR_PID_TURN_FINE_W      60.0f   /* 最后 8 度的差速上限 mm/s（40 太小，静摩擦会停在半路） */
#define CAR_PID_TURN_ACCEL_MM_S2 1200.0f  /* 转弯差速指令加速斜坡 mm/s^2；0 = 不限制 */
#define CAR_PID_TURN_SETTLE_MS     300U   /* 到位后先主动刹住等这么久，再判断最终误差 */
#define CAR_PID_TURN_FINAL_TOL_DEG 0.5f   /* 停稳后允许的最终误差 */
#define CAR_PID_TURN_MIN_ERR_DEG 0.5f     /* 误差大于这个角度就保底给最小速度，防止卡住少转 */
#define CAR_PID_TURN_MIN_W       40.0f    /* 上面那个最小差速，mm/s */

/* 转弯补偿：每次转弯"提前"停下这么多度，用来抵消真车每次都多转一点。
   比如每次 90 度都多转 2 度，就填 2.0；改大 = 转得更少。
   只对 |角度| > 10 度的正常导航转弯生效，小角度修正不补。
   如果 180 度多转的量差不多是 90 度的两倍，那是比例误差，
   改上面的 CAR_PID_YAW_SCALE 更合适。0 = 不补偿 */
#define CAR_PID_TURN_TRIM_DEG    -0.3f   /* 负值 = 多转这么多度，抵消“停在容差近边”的少量少转 */
/* 大角度转弯（>135 度，主要是 180 度）单独补偿。
   正值 = 少转，负值 = 多转。以前填 0.8（少转），新 IMU 下会明显转不到位，
   现在填 0（暂时关闭）；测 180 度不补偿的效果，多转就往正数调，少转就往负数调。 */
#define CAR_PID_TURN_TRIM_BIG_DEG  0.0f

/*===================== yaw 方向 =====================*/
/* +1 = IMU 平放（Z 轴朝上），逆时针 yaw 增大；装反了就改成 -1。
   实车验证：车头往左偏时应该加速左轮把车头拉回来；之前取 -1 时
   反而加速右轮（越纠越偏、一直转），说明反馈符号反了，所以取 +1。 */
#define CAR_PID_YAW_SIGN         +1.0f

/* yaw 比例系数：如果实车每次转 90° 都固定多转/少转同一个比例，改这里。
   例如命令 90° 实际转了 92°：填 92.0f / 90.0f = 1.022。
   当前取 1.02（IMU 实测少报约 2%，转 180 度需要这个补偿）。
   如果 180 度还是多转，把 CAR_PID_TURN_TRIM_BIG_DEG 填 0.5~1.0（正值 = 少转）。 */
#define CAR_PID_YAW_SCALE        1.00f


/*===================== 轮速环（每个轮子一个） =====================*/
/* 输入：目标 mm/s 和编码器测出来的 mm/s；输出：PWM */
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
#define CAR_PID_YAW_KP           10.00f   /* 16 -> 10，降低航向环增益，抑制越晃越大 */
#define CAR_PID_YAW_KI           3.50f
#define CAR_PID_YAW_KD           0.80f
#define CAR_PID_YAW_I_LIMIT      50.0f    /* 限积分，防止长直线越积越大来回甩 */
#define CAR_PID_YAW_DEADBAND     0.5f    /* 航向死区：小幅抖动不去较劲，直行更稳 */
#define CAR_PID_YAW_W_MAX        120.0f   /* 250 -> 120，转向修正量上限，防止内侧轮被差速压到 0 */

/* 被撞/打滑时航向误差会突然很大：先减速稳住方向，别一边高速一边抢方向 */
#define CAR_PID_RECOVER_DEG      8.0f    /* 航向误差超过它进入恢复模式 */
#define CAR_PID_RECOVER_MIN_K    0.35f   /* 恢复时速度最低降到巡航的这么多 */

/*===================== 原地转角度环 =====================*/
/* 输入：目标 yaw 和当前 yaw（度）；输出：左右差速 mm/s */
#define CAR_PID_TURN_KP          7.00f
#define CAR_PID_TURN_KI          2.00f
#define CAR_PID_TURN_KD          0.80f
#define CAR_PID_TURN_I_LIMIT     150.0f

/*===================== 动作状态 =====================*/
/* 数值顺序和 mecanum_move.h 的 MotionState_t 一致，main.c 显示状态时好对照 */
typedef enum
{
    CARPID_IDLE = 0,    /* 空闲，没在动 */
    CARPID_RUNNING,     /* 正在走 / 正在转 */
    CARPID_DONE,        /* 正常到位，已刹车 */
    CARPID_TIMEOUT,     /* 超时，已强制刹车 */
    CARPID_ABORTED,     /* 被 CarPID_Stop() 叫停 */
    CARPID_ERROR        /* 运行中 IMU 丢了（原地转只有这一种情况） */
} CarPIDState_t;

/*===================== 初始化 / 主循环 =====================*/
/**
  * 上电初始化一次。
  * 初始化各个 PID、清状态、记录 yaw 起点。
  * 【调用顺序】放在 Motor_Init()、WheelEncoder_Init()、IMU_Init() 之后。
  */
void CarPID_Init(void);

/**
  * 【必须放在 while(1) 里反复调】PID 运动状态机。
  * 不 delay、不等待。内部按 CAR_PID_PERIOD_MS 的节拍跑控制，
  * 调得比 10ms 更勤也不会重复算。
  * 刷 OLED 会阻塞几十毫秒，尽量把本函数放在刷屏之前调。
  */
void CarPID_Task(void);

/*===================== 启动动作（立刻返回） =====================*/
/**
  * 直着走指定距离，走的过程中用 PID 保持车头方向。
  * mm     正 = 前进，负 = 后退，单位毫米
  * speed  轮子线速度上限，单位 mm/s（建议 200~400）
  * 返回   1 = 已启动，0 = 被拒绝
  * 【注意】只有编码器能动起来才能走；IMU 没准备好时仍然能直行，
  *         只是不纠正车头方向（四个轮子的速度环还在工作）。
  */
u8 CarPID_DriveDistance(s32 mm, s16 speed);

/**
  * 斜着走 45°：前进的同时横向平移，车头方向保持不变。
  * mm     沿【斜线】实际走过的距离，单位 mm（OLED 的 NOW/REM 也按它显示）
  * speed  沿斜线的速度上限，单位 mm/s（建议 150~220，太快四个轮子会顶到限幅）
  * right  1 = 向右前方斜走，0 = 向左前方斜走
  * 返回   1 = 已经启动，0 = 参数不对 / 正在忙 / 还在跑
  * 【注意】只支持向前斜走。斜走时四个轮子的目标是 vx±vy，有两个轮子几乎不转，
  *         横向全靠辊子打滑，实际路线会比设定值略偏，属于麦轮结构的正常现象。
  */
u8 CarPID_DriveDiagonal(s32 mm, s16 speed, u8 right);

/**
  * 横着平移指定距离（麦轮特有），车头方向保持不变。
  * mm     正 = 向右平移，负 = 向左平移，单位 mm
  * speed  横移速度上限，单位 mm/s（建议 200~350）
  * 返回   1 = 已经启动，0 = 参数不对 / 正在忙 / 还在跑
  * 【注意】横移全靠辊子打滑，实际距离会比设定值略少，
  *         和 Motion_StrafeDistance() 的 MOTION_STRAFE_GAIN 是同一回事。
  */
u8 CarPID_StrafeDistance(s32 mm, s16 speed);

/**
  * 指定下一次距离动作启动时锁定的绝对航向（用 CarPID_GetYaw() 的坐标）。
  * 不调用时，每次动作都把启动瞬间的车头方向当作正前方。
  * 【用途】斜走 -> 直行连续跑时，在斜走前和直行前各调用一次，
  *         让两段锁同一个车头角度；斜走结束剩几度偏差，直行会自己纠回来。
  * 只对下一次 CarPID_DriveDistance / CarPID_DriveDiagonal / CarPID_StrafeDistance 启动有效。
  */
void CarPID_SetNextYawTarget(float yaw_deg);


/**
  * 原地旋转指定角度（相对当前车头）。
  * yaw_deg  【逆时针为正，顺时针为负】，单位度
  * speed    旋转时轮子线速度上限，单位 mm/s（建议 200~350）
  * 返回     1 = 已启动，0 = 被拒绝（IMU 没准备好 / 参数不合法 / 正在忙）
  * 【必须】新 IMU 模块已经初始化完成，并且开始输出欧拉角。
  */
u8 CarPID_TurnAngle(float yaw_deg, s16 speed);
u8 CarPID_TurnAngleExtra(float yaw_deg, s16 speed, float extra_more_deg);

/* 精细原地转：到位容差收到 ±0.6°/±0.4°，给放置对位这种 1~2 度的小修正用 */
u8 CarPID_TurnAngleFine(float yaw_deg, s16 speed);

/**
  * 转到绝对航向角（相对上电时的姿态），自动选最近的方向转。
  * yaw_deg  【逆时针为正，顺时针为负】，单位度
  * 返回     1 = 已启动，0 = 被拒绝
  * 注意：没有磁力计，yaw 是陀螺积分出来的，上电时间长了会慢慢漂，
  *       长时间运行后 "绝对航向" 会越来越不准，定角优先用 TurnAngle()。
  */
u8 CarPID_TurnToYaw(float yaw_deg, s16 speed);

/*===================== 停止 / 读状态 =====================*/
/**
  * 急停：四个轮子马上刹车。
  * 只有正在跑的时候状态才置成 CARPID_ABORTED；没在跑就只刹车、不动状态，
  * 免得把 DONE / TIMEOUT 这些刚跑出来的结果盖掉。
  */
void CarPID_Stop(void);

/* 当前状态 */
CarPIDState_t CarPID_GetState(void);

/* 当前连续 yaw（已经按 CAR_PID_YAW_SIGN 修正过，逆时针为正，单位度） */
float CarPID_GetYaw(void);

/* 本次转动的目标角度（相对起始车头，逆时针为正），主循环显示用 */
float CarPID_GetTargetYaw(void);

/* 相对起始车头转了多少度（逆时针为正），主循环显示用 */
float CarPID_GetYawRel(void);

/* 本次转动的剩余角度误差（度），带符号；没在转的时候是上一次的值 */
float CarPID_GetYawError(void);

/* 上一次转弯相对"指令角度"的真实残差（度），负 = 多转了 */
float CarPID_GetTurnError(void);

/* 1 = IMU 已就绪，直行的航向环真正在工作；
   0 = 没有航向修正，只是四个轮子的速度闭环在跑（车还是会走，但会跑偏） */
u8 CarPID_YawReady(void);

/* 本次动作的目标距离（mm，带符号，前进为正） */
s32 CarPID_GetTargetMM(void);

/* 还差多少毫米没走完（定距动作有效；停下时可能还剩一点点） */
s32 CarPID_GetRemainMM(void);

/**
  * 是不是已经进入最后那段减速区间了。
  * 【给 main.c 刷屏判断用】返回 1 时别刷屏，让控制循环跑快一点。
  * 没在运动时一律返回 0。
  */
u8 CarPID_InSlowZone(void);

#endif
