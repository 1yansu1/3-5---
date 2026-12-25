#ifndef __NAV_ROUTE_H
#define __NAV_ROUTE_H

#include "sys.h"

/*============================ A* 路线执行 ============================*/
/* 从启停区 1 出发，按比赛初赛流程走一遍：
     二维码 -> 原料区 -> 粗加工区(放) -> 粗加工区(取) -> 暂存区(放)
     -> 原料区 -> 粗加工区(放) -> 粗加工区(取) -> 暂存区(码垛) -> 回启停区 1

   每个点位默认停 NAV_ACTION_PAUSE_MS 毫秒；原料区抓取和粗加工区
   三圆对位会等 main.c 的动作完成（Nav_ActionBusy / Nav_ActionDone）。
   扫码、粗加工区取料、暂存区目前只停车等待。

   场地坐标和方向角定义见 nav_astar.h。
   启停区 1：车中心大约放在 (2225, 175) mm，车头朝图左（180°）。
   如果实际摆放方向不同，改 nav_route.c 里的 NAV_START_HEADING。 */

void Nav_Init(void);        /* 上电调一次：建图 */

/* 启停区选择：默认启停区 1。要在 Nav_Start() 之前调用。
   两个区的区别只有起步位置和斜走方向，二维码之后的路线完全一样。 */
#define NAV_ZONE_1  1U
#define NAV_ZONE_2  2U
void Nav_SelectZone(u8 zone);
void Nav_Start(void);       /* 从启停区 1 开始跑整条路线 */
void Nav_Stop(void);        /* 中止并刹车 */
void Nav_Task(void);        /* 主循环每圈调用 */
void Nav_Show(void);        /* OLED 显示（约 10Hz 调用） */
u8   Nav_IsRunning(void);   /* 1 = 正在跑路线 */

/* 原料区抓取：main 用这两个接口配合 Nav_Task  --  --  --  --  -- */
u8   Nav_ActionBusy(void);  /* 1 = 正在等抓取动作完成 */
u8   Nav_ActionIsPlace(void); /* 1 = 当前在等粗加工区的三圆视觉对位 */
u8   Nav_ActionIsQr(void);
u8   Nav_ActionIsRaw(void);   /* 1 = 当前在原料区等待抓取 */    /* 1 = 当前在等二维码扫描，不启动抓取 */
u8   Nav_ActionIsStore(void); /* 1 = 当前是暂存区放置（只放不收） */
void Nav_SetHeading(s16 heading); /* 外部动作改变车头后同步 Nav 的 heading */
float Nav_FieldYaw(s16 heading);
u8   Nav_IsPastQr(void);
u8   Nav_RadarScanActive(void); /* 1 = 正在雷达扫描流程（舵机2在70°/收回过程中，不要强制回270） */ /* 1 = 已经过二维码区（之后串口屏保持显示任务码） */ /* 场地朝向 -> 当前 IMU 绝对 yaw（视觉对位锁定用） */
void Nav_ActionDone(void);  /* 抓取完成，通知导航继续走 */
void Nav_QrReady(void);     /* 已收到二维码：二维码位立刻放行 */

#endif
