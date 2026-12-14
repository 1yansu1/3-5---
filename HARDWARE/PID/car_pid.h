#ifndef __CAR_PID_H
#define __CAR_PID_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 麦轮小车 PID 运动控制：直线 / 定距 / 定角度
//
// 【当前实现状态（X42S 闭环步进版本）】
//   直线：距离外环 s_dist_pid + 直行航向环 s_yaw_pid -> 四轮目标 mm/s。
//   转弯：X42S 位置模式先快速转大部分角度（编码器前馈），停稳后由
//         s_turn_closed_pid 用 IMU yaw 做最后几度闭环修正；目标为相对角，
//         重启不受初始朝向影响。纯陀螺仪转弯 PID 仅在 USE_ENCODER=0 时使用。
//   轮速：X42S 驱动器内部用电机编码器闭环，MCU 不再跑 s_wheel_pid
//         （旧 TB6612 直流电机版本遗留，CAR_PID_WHEEL_* 当前无效）。
//
//
// 和 HARDWARE/MECANUM/mecanum_move.c 的区别：
//   mecanum_move.c  按圈数走，四个轮子各自闭环，但没有速度环和航向环；
//   本文件          距离/航向外环 + 编码器转弯前馈 + IMU 转弯修正；轮速闭环在 X42S 内部。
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
// 【控制结构（X42S 版本）】
//   直行：
//       距离外环 PID（四个轮子平均里程 -> 目标前进速度）
//         + 航向 PID（IMU yaw -> 左右差速，把车头掰回起始方向）
//         + X42S 驱动器内部速度环（目标 mm/s -> 电机编码器闭环）
//   原地转：
//       编码器位置模式前馈（固定弧长）+ s_turn_closed_pid（IMU yaw 误差 -> 左右差速）
//         + X42S 驱动器内部速度环（目标 mm/s -> 电机编码器闭环）
//
// 【为什么能走直线】
//   只让四个轮子速度一样，地面摩擦、电机差异还是会让车慢慢歪。
//   航向 PID 拿 IMU 的 yaw 当反馈，全程把车头拉回起始方向，所以是
//   "一路走直线"，不是走到终点才歪回来。
//   没装 IMU 也能直行（X42S 内部速度环保持四轮同速），但不会纠正车头方向；
//   原地转现在需要 IMU 做闭环修正，没准备好时 CarPID_TurnAngle() 直接返回 0。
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

/* 可调参数（速度、PID、转弯补偿、融合参数）统一放在 USER/app_config.h，
   本文件只保留接口和状态定义。 */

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

/* 本次转弯轮编码器算出的转角（度，逆时针为正），标定 WHEEL_GAIN 用 */
float CarPID_GetTurnWheelDeg(void);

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


/* 终点回启停区：记下起步斜走完成后的左右轮差（车头基准） */
void  CarPID_HomeMark(void);

/* 回到起点车头还需要转多少度（逆时针为正）；0 = 不用转/没有基准 */
float CarPID_HomeTurnDeg(void);

#endif
