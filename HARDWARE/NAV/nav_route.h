#ifndef __NAV_ROUTE_H
#define __NAV_ROUTE_H

#include "sys.h"

/*============================ A* 路线执行 ============================*/
/* 从启停区 1 出发，按比赛初赛流程走一遍：
     二维码 -> 原料区 -> 粗加工区(放) -> 粗加工区(取) -> 暂存区(放)
     -> 原料区 -> 粗加工区(放) -> 粗加工区(取) -> 暂存区(码垛) -> 回启停区 1

   每个需要扫码 / 搬运 / 放置的点都会停 NAV_ACTION_PAUSE_MS 毫秒，
   现在只是停车等待，后面在 Nav_ActionBegin() 里接动作表。

   场地坐标和方向角定义见 nav_astar.h。
   启停区 1：车中心大约放在 (2225, 175) mm，车头朝图左（180°）。
   如果实际摆放方向不同，改 nav_route.c 里的 NAV_START_HEADING。 */

void Nav_Init(void);        /* 上电调一次：建图 */
void Nav_Start(void);       /* 从启停区 1 开始跑整条路线 */
void Nav_Stop(void);        /* 中止并刹车 */
void Nav_Task(void);        /* 主循环每圈调用 */
void Nav_Show(void);        /* OLED 显示（约 10Hz 调用） */
u8   Nav_IsRunning(void);   /* 1 = 正在跑路线 */

/* 原料区抓取：main 用这两个接口配合 Nav_Task  --  --  --  --  -- */
u8   Nav_ActionBusy(void);  /* 1 = 正在等抓取动作完成 */
u8   Nav_ActionIsPlace(void); /* 1 = 当前在等粗加工区的三圆视觉对位 */
void Nav_ActionDone(void);  /* 抓取完成，通知导航继续走 */

#endif
