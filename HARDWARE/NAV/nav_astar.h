#ifndef __NAV_ASTAR_H
#define __NAV_ASTAR_H

#include "sys.h"

/*============================ 场地栅格地图 / A* ============================*/
/* 场地坐标（和比赛示意图一致）：
     原点在场地左上角，x 向右，y 向下，单位 mm，场地 2400 x 2400。
     方向角：0 = 图右（+x），90 = 图下（+y），180 = 图左（-x），270 = 图上（-y）。
   栅格：50mm 一格，共 48 x 48 格。
   只走上下左右四邻域（不走斜线），这样小车只要直行 + 90° 原地转。 */

#define NAV_GRID_W        48
#define NAV_GRID_H        48
#define NAV_CELL_MM       50
#define NAV_FIELD_MM      2400

/* 车体半宽 + 安全余量（mm）。按比赛最大 300x300 车体算：
   150 半宽 + 10 余量 = 160。实车更小可以改小，路径会更贴近障碍。 */
#define NAV_CLEAR_MM      160

/* 一条路径最多存多少个栅格点 */
#define NAV_MAX_PATH      512

/* 上电调一次：按场地尺寸和障碍物生成 s_blocked[] */
void Nav_BuildMap(void);

/* 规划一条路径（参数是栅格坐标 0..47）。
   返回 1 = 成功；0 = 失败（越界 / 起点终点在障碍里 / 不连通）。
   成功后用 Nav_GetPathLen() / Nav_GetPathX() / Nav_GetPathY() 取路径。
   start_dir 是起步车头方向：0=图右，1=图下，2=图左，3=图上；
   传 0xFF 表示不限制。A* 会尽量少转弯，起步方向不对会有惩罚。 */
u8  Nav_Plan(u8 sx, u8 sy, u8 gx, u8 gy, u8 start_dir);

u16 Nav_GetPathLen(void);
u8  Nav_GetPathX(u16 i);
u8  Nav_GetPathY(u16 i);

/* 调试用：这个格子是不是障碍 */
u8  Nav_IsBlocked(u8 cx, u8 cy);

/* 雷达障碍：把雷达扫到的障碍场地坐标(mm)按车体安全余量标进 48x48 地图 */
void Nav_ClearRadarObstacles(void);
void Nav_AddRadarObstacleMM(s16 x_mm, s16 y_mm);
void Nav_AddRadarObstacleRectMM(s16 x0, s16 y0, s16 x1, s16 y1);
u8   Nav_IsRadarBlocked(u8 cx, u8 cy);

#endif
