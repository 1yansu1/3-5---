#include "mecanum_move.h"
#include "tick.h"       /* 1ms 心跳，超时和用时都靠它 */

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 麦轮闭环运动状态机
//
//怎么用、哪些准哪些不准、精度怎么调，全写在 mecanum_move.h 的文件头里，
//这里只说实现。整个文件就三件事：
//
//   1) Motion_Start()  —— 公共的启动函数，三个 Motion_xxx 都调它。
//                        记下目标(圈数)和"启动时四个轮子的计数"，然后
//                        立刻发一次电机指令就返回，不等。
//   2) Motion_Output4() —— 把“要多快”翻译成电机指令，而且是四个轮子【各自】
//                        一份：每个轮子拿自己的圈数跟四个轮子的平均进度比，
//                        快的扣一点、慢的加一点，到点的先单独刹住等别人。
//                        方向符号从 Mecanum_Mix() 要，一行新的电机驱动都不写。
//                        只转一个轮子的（WHL1）走 Motion_OutputOne()。
//   3) Motion_Task()   —— 主循环反复调。读圈数 → 算还剩多少 → 减速带里
//                        降速 → 到了/超时就刹车。
//
//【为什么不直接读"轮子转了多少圈"而要先记基准】
//   WheelEncoder_GetCount() 是"上电到现在"的总计数，是给屏幕看的。
//   状态机要的是"这次动作开始之后转了多少"，所以启动时先把四个计数抄下来
//   当基准，之后一律用 当前 - 基准。这样不用每次动作都去清编码器，
//   屏幕上的累计圈数也不会被运动函数偷偷清掉。
//
//【单位】
//   内部只有"圈数"一种单位（对外报 mm 时才乘周长），因为 mm 和圈数两套
//   单位同时存在最容易改一处忘一处。目标恒存成正数，方向单独用 s_dir 记，
//   比较大小的时候只比正数，不用管符号，少一大类 bug。
//
//【四个轮子为什么能转一样多：四轮各自闭环】
//   开环的时候四个轮子发的是同一个 PWM，但四个电机的摩擦、减速箱阻力、
//   轮子和地面的接触不可能完全一样（同一个 PWM 实测左右就差 11%），
//   走 500mm 能歪出五六十毫米，圈数也差一两成。
//   所以闭环不能“看四个轮子的平均值”——平均值到点了四个一起断电，跑在
//   前面的轮子早就多转了，平均值的闭环天生管不了个体差异。现在是【每个
//   轮子看自己的圈数】，三件事：
//       a) 减速：整个车共用一条减速曲线（按剩得最多的那个轮子算），什么
//          时候开始减速、刹在哪儿，和以前一样；
//       b) 同步：比平均进度领先的扣速度、落后的加速度（MOTION_SYNC_GAIN），
//          全程都在纠，所以车是一路走直线，不是走到最后才开始拐回来；
//       c) 到点：谁先到 MOTION_STOP_AT_REVS 谁先刹住，在那儿等剩下的追。
//          四个最后停下的位置是同一个，圈数自然就齐了——不是靠“四个一起
//          断电”撞运气，是靠“快的等慢的”。
//   副作用：某个轮子编码器坏了或者被卡住，它会一直“落后”，别的轮子就停下
//   来等它，最后超时报 TOUT。这是对的，别去把超时关掉。
//////////////////////////////////////////////////////////////////////////////////

/*===================== 内部参数 =====================*/
/* 速度上限用 pwm.h 里的 MOTOR_SPEED_MAX（500），不在这儿另定一个 */


/* 反馈量的三种取法 */
#define MKIND_NONE              0U      /* 空闲 */
#define MKIND_AVG4_SIGNED       1U      /* 四轮带符号圈数的平均：前进/后退/四轮同转 */
#define MKIND_AVG4_ABS          2U      /* 四轮圈数绝对值的平均：横移（两正两反，只能取绝对值） */
#define MKIND_ONE_SIGNED        3U      /* 单个轮子 */

/* 横移打滑补偿 MOTION_STRAFE_GAIN 在 mecanum_move.h 的调参段里，
   因为它是个"要拿尺子量了才能定"的数，和减速带那些放一起好找 */

/*===================== 内部状态 =====================*/
static MotionState_t s_state = MOTION_IDLE;
static u8   s_kind         = MKIND_NONE;    /* 现在用哪种取法算进度 */
static float s_target_revs = 0.0f;          /* 目标圈数，恒为正 */
static s32  s_target_mm    = 0;             /* 对外报的目标距离（带符号） */
static float s_revs_to_mm  = WHEEL_CIRCUM_MM; /* 圈数换算回 mm 的系数（横移那条路会被 GAIN 改） */
static s16  s_speed_mag    = 0;             /* 巡航速度，恒为正 */
static s8   s_dir          = 1;             /* 方向：+1 / -1 */
static MotorId_t s_wheel   = MOTOR_leftup;  /* MKIND_ONE_SIGNED 用 */
static s32  s_base_count[MOTOR_COUNT];      /* 启动时四个轮子的计数，当基准 */
static u32  s_start_ms     = 0U;
static u32  s_elapsed_ms   = 0U;
static float s_remain      = 0.0f;          /* 还剩多少圈没走完，恒 >= 0 */

//四个轮子（当前 - 基准）带符号圈数的平均
//前进/后退/四轮同转时四个轮子同向同速，这个平均值就是"车轮滚过的圈数"
static float Motion_AvgSigned(void)
{
	s32 sum = 0;
	u8  i;

	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		sum += WheelEncoder_GetCount((MotorId_t)i) - s_base_count[i];
	}

	return (float)sum / ((float)MOTOR_COUNT * ENCODER_COUNTS_PER_REV);
}

//四个轮子圈数绝对值的平均
//横移的时候两个轮子正转、两个反转，带符号平均会互相抵消成 0，
//所以只对"滚了多远"取绝对值再平均。方向由命令决定，不看测量值。
static float Motion_AvgAbs(void)
{
	s32 sum = 0;
	s32 d;
	u8  i;

	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		d = WheelEncoder_GetCount((MotorId_t)i) - s_base_count[i];
		if (d < 0) { d = -d; }
		sum += d;
	}

	return (float)sum / ((float)MOTOR_COUNT * ENCODER_COUNTS_PER_REV);
}

//已经走了多少圈（恒 >= 0，反着走的负值会被夹成 0）
static float Motion_Travelled(void)
{
	float t;

	switch (s_kind)
	{
		case MKIND_AVG4_SIGNED:
			t = Motion_AvgSigned() * (float)s_dir;
			break;

		case MKIND_AVG4_ABS:
			t = Motion_AvgAbs();    /* 绝对值本来就是正的，不用再乘方向 */
			break;

		case MKIND_ONE_SIGNED:
			t = (float)(WheelEncoder_GetCount(s_wheel) - s_base_count[(u32)s_wheel])
			    / ENCODER_COUNTS_PER_REV * (float)s_dir;
			break;

		default:
			t = 0.0f;
			break;
	}

	if (t < 0.0f) { t = 0.0f; }
	return t;
}

//减速带：整个车离目标还剩 remain 圈时该给多大速度（PWM，恒为正）。
//离目标 >= 减速带宽度的就是巡航速度；进了减速带按比例往下压，压到底不低于
//MOTION_MIN_SPEED（太低了轮子推不动，会卡在那儿等到超时）。
//四个轮子共用同一条曲线，所以“什么时候开始减速、刹在哪儿”和以前一样。
static s16 Motion_RampSpeed(float remain)
{
	float spd;

	if (MOTION_SLOW_ZONE_REVS <= 0.0f) { return s_speed_mag; }
	if (remain >= MOTION_SLOW_ZONE_REVS) { return s_speed_mag; }

	spd = (float)s_speed_mag * remain / MOTION_SLOW_ZONE_REVS;
	if (spd < (float)MOTION_MIN_SPEED)
	{
		spd = (float)MOTION_MIN_SPEED;

		/* 下限也不能超过巡航速度：要是有人的巡航速度比 MOTION_MIN_SPEED
		   还小（比如 speed 给 80），下面的限幅会把速度抬到 100，
		   那就成了“快到了反而加速”，是个笑话 */
		if (spd > (float)s_speed_mag) { spd = (float)s_speed_mag; }
	}

	return (s16)spd;
}

//某一个轮子【自己】已经走了多少圈（>= 0）。
//口径和 Motion_Travelled() 一样：能带符号就算上方向，只有横移那一路
//（四个轮子两正两反）才退化成取绝对值，不然四个加起来会互相抵消成 0。
static float Motion_WheelTravelled(u8 i)
{
	s32   d = WheelEncoder_GetCount((MotorId_t)i) - s_base_count[i];
	float t;

	if (s_kind == MKIND_AVG4_ABS)
	{
		if (d < 0) { d = -d; }
		t = (float)d / ENCODER_COUNTS_PER_REV;
	}
	else
	{
		t = (float)d / ENCODER_COUNTS_PER_REV * (float)s_dir;
	}

	if (t < 0.0f) { t = 0.0f; }
	return t;
}

//单个轮子的输出：MKIND_ONE_SIGNED 专用（WHL1 那个“只转一个轮子”）。
//只有一个轮子在动，它自己就是一个闭环，不用同步。
//四轮模式走 Motion_Output4()，不走这儿。
static void Motion_OutputOne(s16 speed)
{
	Motor_SetSpeed(s_wheel, speed);
}

//【四轮各自闭环】—— 本文件的核心。为什么这么写见文件头那一段。
//
//   1) 方向符号表从 Mecanum_Mix() 要：横移时四个轮子两正两反，光看 s_dir
//      推不出来，只有运动学算得出来；
//   2) 减速曲线四个轮子共用同一条（按剩得最多的那个轮子算）；
//   3) 同步微调 + 到点单独刹车，让四个轮子最后停在同一个位置。
static void Motion_Output4(void)
{
	s16   mix[MOTOR_COUNT];
	s16   base;
	s16   lim;
	s16   trim;
	s16   spd;
	float avg;
	float trav;
	float err;
	u8    i;

	/* 1) 方向符号表：vx / vy 给个 1 就行，只看正负不看大小 */
	if (s_kind == MKIND_AVG4_ABS)
	{
		Mecanum_Mix(0, 1, 0, mix);      /* 横移：走 vy */
	}
	else
	{
		Mecanum_Mix(1, 0, 0, mix);      /* 前进 / 后退 / 四轮同转：走 vx */
	}

	/* 2) 整个车的减速曲线，四个轮子共用同一条 */
	base = Motion_RampSpeed(s_remain);
	lim  = (s16)(base / MOTION_SYNC_DIV);

	avg = Motion_Travelled();

	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		trav = Motion_WheelTravelled(i);

		/* 3) 这个轮子自己到点了：单独刹住，等别的轮子追上来。
		      不是四个一起断电，这是四个轮子最后能停齐的关键 */
		if ((s_target_revs - trav) <= MOTION_STOP_AT_REVS)
		{
			Motor_SetSpeed((MotorId_t)i, 0);
			continue;
		}

		/* 4) 同步微调：领先平均进度的少给，落后的多给。
		      上限是当前速度的 1/MOTION_SYNC_DIV，扣不成负数，
		      也防着某一路编码器坏了被一路加到满速 */
		err  = trav - avg;
		trim = (s16)(err * (float)MOTION_SYNC_GAIN);
		if (trim >  lim) { trim =  lim; }
		if (trim < -lim) { trim = -lim; }

		/* 5) 方向：先按横移那个符号表翻正负，再按整体方向 s_dir 翻一次 */
		spd = (s16)(base - trim);
		if (mix[i] < 0) { spd = (s16)(-spd); }
		Motor_SetSpeed((MotorId_t)i, (s16)(spd * s_dir));
	}
}

//刹车。不管现在动的是一个轮子还是四个，Mecanum_Stop() 都能全刹住
static void Motion_StopNow(void)
{
	Mecanum_Stop();
}

//公共启动函数：三个 Motion_xxx 最后都走这里
//kind       用哪种取法算进度
//revs_abs   目标圈数，恒为正
//dir        +1 / -1
//speed      巡航速度，内部取绝对值
//wheel      只有 MKIND_ONE_SIGNED 用得上
//mm         对外报的目标距离（带符号，用户原来给的那个数）
//revs_to_mm 圈数换算回 mm 的系数
static u8 Motion_Start(u8 kind, float revs_abs, s8 dir, s16 speed,
                       MotorId_t wheel, s32 mm, float revs_to_mm)
{
	u8 i;

	if (speed < 0) { speed = (s16)(-speed); }
	if (speed == 0)         { return 0; }   /* 速度给 0 就没意义了 */
	if (speed > MOTOR_SPEED_MAX) { speed = MOTOR_SPEED_MAX; }
	if (revs_abs <= 0.0f)   { return 0; }   /* 距离给 0 也没意义 */

	/* 上一个动作还在跑，就不接新活。想换动作要先 Motion_Abort() */
	if (s_state == MOTION_RUNNING) { return 0; }

	/* 抄基准：以后一律用 当前 - 基准，不用动编码器里的累计值 */
	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		s_base_count[i] = WheelEncoder_GetCount((MotorId_t)i);
	}

	s_kind        = kind;
	s_target_revs = revs_abs;
	s_target_mm   = mm;
	s_revs_to_mm  = revs_to_mm;
	s_speed_mag   = speed;
	s_dir         = dir;
	s_wheel       = wheel;
	s_remain      = revs_abs;
	s_start_ms    = Tick_Get();
	s_elapsed_ms  = 0U;
	s_state       = MOTION_RUNNING;

	if (kind == MKIND_ONE_SIGNED)
	{
		Motion_OutputOne((s16)(speed * dir));   /* 立刻发一次，不等第一个 Task */
	}
	else
	{
		Motion_Output4();       /* 四轮各自闭环：刚起步四个轮子一样快 */
	}

	return 1;
}

//mm 取绝对值换算成圈数
static float Motion_MMToRevs(s32 mm)
{
	s32 a = mm;

	if (a < 0) { a = -a; }
	return (float)a / WHEEL_CIRCUM_MM;
}

//初始化：启动 1ms 心跳 + 清状态 + 编码器清零
//【要在 WheelEncoder_Init() 之后调】
void Motion_Init(void)
{
	u8 i;

	Tick_Init();    /* 状态机的超时、界面限速都要用它，重复调也没事 */

	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		s_base_count[i] = 0;
	}

	s_state       = MOTION_IDLE;
	s_kind        = MKIND_NONE;
	s_target_revs = 0.0f;
	s_target_mm   = 0;
	s_revs_to_mm  = WHEEL_CIRCUM_MM;
	s_speed_mag   = 0;
	s_dir         = 1;
	s_wheel       = MOTOR_leftup;
	s_remain      = 0.0f;
	s_start_ms    = Tick_Get();
	s_elapsed_ms  = 0U;

	WheelEncoder_ResetAll();    /* 屏幕上的累计圈数从 0 开始，好读数 */
}

//主循环里反复调。不阻塞、不 delay，随时可以进来。
void Motion_Task(void)
{
	float remain;
	float r;
	u8    i;

	if (s_state != MOTION_RUNNING) { return; }

	s_elapsed_ms = Tick_Elapsed(s_start_ms);

	/* ---- 单轮模式（WHL1）：只有一个轮子在动，它自己就是一个闭环 ---- */
	if (s_kind == MKIND_ONE_SIGNED)
	{
		remain = s_target_revs - Motion_Travelled();
		if (remain < 0.0f) { remain = 0.0f; }
		s_remain = remain;

		/* 走到了 或者 超时了，都刹车收工 */
		if (remain <= MOTION_STOP_AT_REVS)
		{
			Motion_StopNow();
			s_state = MOTION_DONE;
			return;
		}

		if (s_elapsed_ms >= MOTION_TIMEOUT_MS)
		{
			Motion_StopNow();
			s_state = MOTION_TIMEOUT;
			return;
		}

		Motion_OutputOne((s16)(Motion_RampSpeed(remain) * s_dir));
		return;
	}

	/* ---- 四轮模式 ---- */
	/* “整体还剩多少”取四个轮子里【剩得最多】的那个（也就是跑得最慢那个）：
	   它最后停，它才代表这个动作还差多少，报给屏幕也最实在。
	   以前用的是四个的平均值，那样万一某一路编码器没接上（计数永远不涨），
	   平均值照样会涨到目标，然后稀里糊涂报 DONE；用剩得最多的那个就会
	   老老实实超时报 TOUT，不骗人。 */
	remain = 0.0f;
	for (i = 0U; i < (u8)MOTOR_COUNT; i++)
	{
		r = s_target_revs - Motion_WheelTravelled(i);
		if (r > remain) { remain = r; }
	}
	s_remain = remain;

	/* 1) 四个轮子全都到点了 —— 刹车收工 */
	if (remain <= MOTION_STOP_AT_REVS)
	{
		Motion_StopNow();
		s_state = MOTION_DONE;
		return;
	}

	/* 2) 超时了 —— 强制刹车 */
	if (s_elapsed_ms >= MOTION_TIMEOUT_MS)
	{
		Motion_StopNow();
		s_state = MOTION_TIMEOUT;
		return;
	}

	/* 3) 还没到 —— 四个轮子各算各的速度，一起发出去 */
	Motion_Output4();
}

//读状态
MotionState_t Motion_GetState(void)
{
	return s_state;
}

//是不是已经到最后那段减速区间了。main.c 拿它决定"这会儿还刷不刷屏"。
//为什么要停刷屏、为什么刷屏会让落点不准，mecanum_move.h 里那条声明写全了。
//这里只强调一点：它只管"该不该刷屏"，跟控制逻辑一点关系都没有，
//真把它删了车也能跑，只是落点会飘 0.1 圈。
u8 Motion_InSlowZone(void)
{
	if (s_state != MOTION_RUNNING) { return 0U; }   /* 没在动就老实刷屏 */
	if (s_remain > MOTION_SLOW_ZONE_REVS) { return 0U; }

	return 1U;
}

//直着走指定距离。mm 正 = 前进，负 = 后退
u8 Motion_DriveDistance(s32 mm, s16 speed)
{
	s8 dir;

	if (mm == 0) { return 0; }
	dir = (mm > 0) ? 1 : -1;

	return Motion_Start(MKIND_AVG4_SIGNED, Motion_MMToRevs(mm), dir, speed,
	                    MOTOR_leftup, mm, WHEEL_CIRCUM_MM);
}

//整体平移指定距离。mm 正 = 向右，负 = 向左
u8 Motion_StrafeDistance(s32 mm, s16 speed)
{
	s8    dir;
	float revs;

	if (mm == 0) { return 0; }
	dir  = (mm > 0) ? 1 : -1;
	revs = Motion_MMToRevs(mm) * MOTION_STRAFE_GAIN;   /* 打滑补偿 */

	return Motion_Start(MKIND_AVG4_ABS, revs, dir, speed,
	                    MOTOR_leftup, mm, WHEEL_CIRCUM_MM / MOTION_STRAFE_GAIN);
}

//四个轮子一起转指定圈数（= 直着走 revs x 周长）
u8 Motion_TurnAllRevs(float revs, s16 speed)
{
	s8    dir;
	float a = revs;

	if (a == 0.0f) { return 0; }
	dir = (a > 0.0f) ? 1 : -1;
	if (a < 0.0f) { a = -a; }

	return Motion_Start(MKIND_AVG4_SIGNED, a, dir, speed, MOTOR_leftup,
	                    (s32)(a * WHEEL_CIRCUM_MM * (float)dir + (dir > 0 ? 0.5f : -0.5f)),
	                    WHEEL_CIRCUM_MM);
}

//只让某一个轮子转指定圈数
u8 Motion_TurnWheelRevs(MotorId_t id, float revs, s16 speed)
{
	s8    dir;
	float a = revs;

	if (a == 0.0f)                     { return 0; }
	if ((u32)id >= (u32)MOTOR_COUNT)   { return 0; }   /* 转成 u32 比，顺带把负数挡掉 */

	dir = (a > 0.0f) ? 1 : -1;
	if (a < 0.0f) { a = -a; }

	return Motion_Start(MKIND_ONE_SIGNED, a, dir, speed, id,
	                    (s32)(a * WHEEL_CIRCUM_MM * (float)dir + (dir > 0 ? 0.5f : -0.5f)),
	                    WHEEL_CIRCUM_MM);
}

//急停
void Motion_Abort(void)
{
	Motion_StopNow();

	/* 只有正在跑才把状态改成 ABORTED。
	   没在跑的时候（比如空闲、或者刚走完显示着 DONE）就只是刹一下车、
	   不动状态，免得把 DONE / TIMEOUT 这些结果给盖掉，屏幕上还想看呢 */
	if (s_state == MOTION_RUNNING)
	{
		s_state      = MOTION_ABORTED;
		s_remain     = 0.0f;
		s_elapsed_ms = Tick_Elapsed(s_start_ms);
	}
}

//这次动作已经跑了多少毫秒
u32 Motion_GetElapsedMS(void)
{
	return s_elapsed_ms;
}

//目标距离(mm)
s32 Motion_GetTargetMM(void)
{
	return s_target_mm;
}

//还差多少毫米（停下来的时候是 MOTION_STOP_AT_REVS 那一点点提前量，不是 0）
s32 Motion_GetRemainMM(void)
{
	return (s32)(s_remain * s_revs_to_mm + 0.5f);
}

//还差多少圈（停下来的时候是 MOTION_STOP_AT_REVS 那一点点提前量，不是 0）
float Motion_GetRemainRevs(void)
{
	return s_remain;
}
