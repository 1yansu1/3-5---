#include "nav_astar.h"

/*============================ 场地障碍 ============================*/
/* 矩形区域用 mm 坐标：x0,y0 = 左上角，x1,y1 = 右下角。
   规划时每个矩形向外扩 NAV_CLEAR_MM，保证车体中心离障碍至少这么远。 */
typedef struct
{
    s16 x0;
    s16 y0;
    s16 x1;
    s16 y1;
} NavRect_t;

static const NavRect_t s_rects[] =
{
    /* 中间四个淡黄色方块（450 x 450，不可行驶） */
    { 550,  550, 1000, 1000},
    {1400,  550, 1850, 1000},
    { 550, 1400, 1000, 1850},
    {1400, 1400, 1850, 1850},

    /* 白色功能区（不可行驶） */
    {   0,  910,  150, 1490},   /* 左侧暂存区 580 x 150 */
    { 910, 2250, 1490, 2400},   /* 底部粗加工区 580 x 150 */
    {1050,    0, 1350,  150}    /* 顶部原料区转盘（直径约 300） */
};

#define NAV_RECT_COUNT  (sizeof(s_rects) / sizeof(s_rects[0]))

/*============================ A* 内部数据 ============================*/
#define NAV_NODE_COUNT  (NAV_GRID_W * NAV_GRID_H)
#define NAV_INF         0xFFFFU
#define NAV_NONE        0xFFFFU
#define NAV_MOVE_COST   10U
#define NAV_HEAP_MAX    4096U
/* 转弯惩罚（整数代价，直行一格是 10）：让 A* 尽量走直线、少转弯，
   也避免等长路径选出一条“先下后左”的楼梯线。180° 转弯惩罚翻倍。 */
#define NAV_TURN_COST   12U

static u8  s_blocked[NAV_NODE_COUNT];
static u8  s_radar_blocked[NAV_NODE_COUNT];   /* 雷达动态障碍（按 NAV_CLEAR_MM 膨胀后的格子） */
static u16 s_g[NAV_NODE_COUNT];
static u16 s_f[NAV_NODE_COUNT];
static u16 s_parent[NAV_NODE_COUNT];
static u8  s_closed[NAV_NODE_COUNT];
static u8  s_indir[NAV_NODE_COUNT];   /* 到这个格子的进入方向，0xFF=起点的虚拟方向 */

static u16 s_heap[NAV_HEAP_MAX];
static u16 s_heap_len;

static u16 s_path[NAV_MAX_PATH];
static u16 s_path_len;

/* 四邻域方向：图右、图下、图左、图上（和场地方向角 0/90/180/270 一致） */
static const s8 s_dir_x[4] = { 1, 0, -1, 0 };
static const s8 s_dir_y[4] = { 0, 1,  0, -1 };

/*============================ 小工具 ============================*/
static u16 nav_node(u8 cx, u8 cy)
{
    return (u16)((u16)cy * NAV_GRID_W + cx);
}

static u8 nav_cell_x(u16 n)
{
    return (u8)(n % NAV_GRID_W);
}

static u8 nav_cell_y(u16 n)
{
    return (u8)(n / NAV_GRID_W);
}

static s16 nav_mm_x(u8 cx)
{
    return (s16)((u16)cx * NAV_CELL_MM + (NAV_CELL_MM / 2U));
}

static s16 nav_mm_y(u8 cy)
{
    return (s16)((u16)cy * NAV_CELL_MM + (NAV_CELL_MM / 2U));
}

/* 这个 mm 坐标是否落在“障碍 + 车体余量”里 */
static u8 nav_rect_blocked(s16 x, s16 y)
{
    u8 i;

    for (i = 0U; i < NAV_RECT_COUNT; i++)
    {
        if ((x >= (s16)(s_rects[i].x0 - (s16)NAV_CLEAR_MM)) &&
            (x <= (s16)(s_rects[i].x1 + (s16)NAV_CLEAR_MM)) &&
            (y >= (s16)(s_rects[i].y0 - (s16)NAV_CLEAR_MM)) &&
            (y <= (s16)(s_rects[i].y1 + (s16)NAV_CLEAR_MM)))
        {
            return 1U;
        }
    }

    return 0U;
}

/*============================ 建图 ============================*/
void Nav_BuildMap(void)
{
    u8  cx;
    u8  cy;
    s16 x;
    s16 y;
    u16 n;

    Nav_ClearRadarObstacles();

    for (cy = 0U; cy < NAV_GRID_H; cy++)
    {
        for (cx = 0U; cx < NAV_GRID_W; cx++)
        {
            n = nav_node(cx, cy);
            x = nav_mm_x(cx);
            y = nav_mm_y(cy);

            /* 场地的四条边也要留出车体余量 */
            if ((x < (s16)NAV_CLEAR_MM) ||
                (x > (s16)(NAV_FIELD_MM - NAV_CLEAR_MM)) ||
                (y < (s16)NAV_CLEAR_MM) ||
                (y > (s16)(NAV_FIELD_MM - NAV_CLEAR_MM)))
            {
                s_blocked[n] = 1U;
            }
            else if (nav_rect_blocked(x, y) != 0U)
            {
                s_blocked[n] = 1U;
            }
            else
            {
                s_blocked[n] = 0U;
            }
        }
    }
}

u8 Nav_IsRadarBlocked(u8 cx, u8 cy)
{
    if ((cx >= NAV_GRID_W) || (cy >= NAV_GRID_H))
    {
        return 1U;
    }
    return s_radar_blocked[nav_node(cx, cy)];
}

void Nav_ClearRadarObstacles(void)
{
    u16 i;

    for (i = 0U; i < NAV_NODE_COUNT; i++)
    {
        s_radar_blocked[i] = 0U;
    }
}

/* 雷达障碍坐标 -> 我们的 48x48 地图格子：障碍中心 NAV_CLEAR_MM 范围内的
   格子都标成雷达障碍，保证车体中心经过时留出安全余量。 */
void Nav_AddRadarObstacleMM(s16 x_mm, s16 y_mm)
{
    u8  cx;
    u8  cy;
    s16 px;
    s16 py;
    s16 dx;
    s16 dy;

    for (cy = 0U; cy < NAV_GRID_H; cy++)
    {
        py = (s16)((u16)cy * NAV_CELL_MM + NAV_CELL_MM / 2U);
        dy = (s16)(py - y_mm);
        if (dy < 0) { dy = (s16)(-dy); }
        if (dy > NAV_CLEAR_MM)
        {
            continue;
        }

        for (cx = 0U; cx < NAV_GRID_W; cx++)
        {
            px = (s16)((u16)cx * NAV_CELL_MM + NAV_CELL_MM / 2U);
            dx = (s16)(px - x_mm);
            if (dx < 0) { dx = (s16)(-dx); }
            if (dx <= NAV_CLEAR_MM)
            {
                s_radar_blocked[nav_node(cx, cy)] = 1U;
            }
        }
    }
}

/* 把地图坐标里的一个矩形区域（x0..x1, y0..y1）直接标成雷达障碍：
   格子中心落在矩形内的格子都封掉。调用方负责把安全余量算进 x0/y0/x1/y1。 */
void Nav_AddRadarObstacleRectMM(s16 x0, s16 y0, s16 x1, s16 y1)
{
    u8  cx;
    u8  cy;
    s16 px;
    s16 py;

    for (cy = 0U; cy < NAV_GRID_H; cy++)
    {
        py = (s16)((u16)cy * NAV_CELL_MM + NAV_CELL_MM / 2U);
        if ((py < y0) || (py > y1))
        {
            continue;
        }

        for (cx = 0U; cx < NAV_GRID_W; cx++)
        {
            px = (s16)((u16)cx * NAV_CELL_MM + NAV_CELL_MM / 2U);
            if ((px >= x0) && (px <= x1))
            {
                s_radar_blocked[nav_node(cx, cy)] = 1U;
            }
        }
    }
}

u8 Nav_IsBlocked(u8 cx, u8 cy)
{
    if ((cx >= NAV_GRID_W) || (cy >= NAV_GRID_H))
    {
        return 1U;
    }
    if (s_radar_blocked[nav_node(cx, cy)] != 0U)
    {
        return 1U;
    }
    return s_blocked[nav_node(cx, cy)];
}

/*============================ 小顶堆（按 f 排序） ============================*/
static void nav_heap_push(u16 n)
{
    u16 i;

    if (s_heap_len >= NAV_HEAP_MAX)
    {
        return;
    }

    i = s_heap_len;
    s_heap_len++;

    while (i > 0U)
    {
        u16 p = (u16)((i - 1U) >> 1);

        if (s_f[s_heap[p]] <= s_f[n])
        {
            break;
        }

        s_heap[i] = s_heap[p];
        i = p;
    }

    s_heap[i] = n;
}

static u16 nav_heap_pop(void)
{
    u16 top;
    u16 last;
    u16 i;
    u16 t;

    top = s_heap[0];
    s_heap_len--;

    if (s_heap_len == 0U)
    {
        return top;
    }

    last = s_heap[s_heap_len];
    s_heap[0] = last;
    i = 0U;

    while (1)
    {
        u16 l = (u16)(i * 2U + 1U);
        u16 r = (u16)(l + 1U);
        u16 m = i;

        if ((l < s_heap_len) && (s_f[s_heap[l]] < s_f[s_heap[m]]))
        {
            m = l;
        }
        if ((r < s_heap_len) && (s_f[s_heap[r]] < s_f[s_heap[m]]))
        {
            m = r;
        }
        if (m == i)
        {
            break;
        }

        t = s_heap[i];
        s_heap[i] = s_heap[m];
        s_heap[m] = t;
        i = m;
    }

    return top;
}

static u16 nav_heuristic(u16 a, u16 b)
{
    s16 dx = (s16)nav_cell_x(a) - (s16)nav_cell_x(b);
    s16 dy = (s16)nav_cell_y(a) - (s16)nav_cell_y(b);

    if (dx < 0) { dx = -dx; }
    if (dy < 0) { dy = -dy; }

    return (u16)(dx + dy) * NAV_MOVE_COST;
}

/*============================ A* 规划 ============================*/
u8 Nav_Plan(u8 sx, u8 sy, u8 gx, u8 gy, u8 start_dir)
{
    u16 start;
    u16 goal;
    u16 cur;
    u16 nb;
    u16 ng;
    u16 i;
    u16 idx;
    u16 len;
    u16 extra;
    u8  delta;
    u8  cx;
    u8  cy;
    u8  d;
    s16 nx;
    s16 ny;

    s_path_len = 0U;

    if ((sx >= NAV_GRID_W) || (sy >= NAV_GRID_H) ||
        (gx >= NAV_GRID_W) || (gy >= NAV_GRID_H))
    {
        return 0U;
    }

    start = nav_node(sx, sy);
    goal  = nav_node(gx, gy);

    if ((Nav_IsBlocked(sx, sy) != 0U) || (Nav_IsBlocked(gx, gy) != 0U))
    {
        return 0U;
    }

    for (i = 0U; i < NAV_NODE_COUNT; i++)
    {
        s_g[i]      = NAV_INF;
        s_f[i]      = NAV_INF;
        s_parent[i] = NAV_NONE;
        s_closed[i] = 0U;
        s_indir[i]  = 0xFFU;
    }

    s_heap_len = 0U;

    s_g[start]      = 0U;
    s_f[start]      = nav_heuristic(start, goal);
    s_parent[start] = NAV_NONE;
    s_indir[start]  = start_dir;
    nav_heap_push(start);

    while (s_heap_len > 0U)
    {
        cur = nav_heap_pop();

        if (s_closed[cur] != 0U)
        {
            continue;
        }
        if (cur == goal)
        {
            break;
        }

        s_closed[cur] = 1U;
        cx = nav_cell_x(cur);
        cy = nav_cell_y(cur);

        for (d = 0U; d < 4U; d++)
        {
            nx = (s16)cx + (s16)s_dir_x[d];
            ny = (s16)cy + (s16)s_dir_y[d];

            if ((nx < 0) || (nx >= (s16)NAV_GRID_W) ||
                (ny < 0) || (ny >= (s16)NAV_GRID_H))
            {
                continue;
            }

            nb = nav_node((u8)nx, (u8)ny);

            if ((Nav_IsBlocked((u8)nx, (u8)ny) != 0U) || (s_closed[nb] != 0U))
            {
                continue;
            }

            /* 进入方向变化要加转弯惩罚：直行 0，90° 加一次，180° 加两次 */
            extra = 0U;
            if (s_indir[cur] != 0xFFU)
            {
                delta = (u8)((d + 4U - s_indir[cur]) % 4U);
                if (delta == 2U)
                {
                    extra = (u16)(2U * NAV_TURN_COST);
                }
                else if (delta != 0U)
                {
                    extra = NAV_TURN_COST;
                }
            }

            ng = (u16)(s_g[cur] + NAV_MOVE_COST + extra);

            if (ng < s_g[nb])
            {
                s_parent[nb] = cur;
                s_g[nb]      = ng;
                s_indir[nb]  = d;
                s_f[nb]      = (u16)(ng + nav_heuristic(nb, goal));

                if (s_heap_len >= NAV_HEAP_MAX)
                {
                    return 0U;
                }
                nav_heap_push(nb);
            }
        }
    }

    if (s_g[goal] == NAV_INF)
    {
        return 0U;
    }

    /* 从终点沿 parent 往回走，倒着放进 s_path，再翻过来 */
    idx = NAV_MAX_PATH;
    cur = goal;

    while (1)
    {
        if (idx == 0U)
        {
            return 0U;      /* 路径太长，缓存放不下 */
        }
        s_path[--idx] = cur;

        if (cur == start)
        {
            break;
        }

        cur = s_parent[cur];
        if (cur == NAV_NONE)
        {
            return 0U;
        }
    }

    len = (u16)(NAV_MAX_PATH - idx);
    for (i = 0U; i < len; i++)
    {
        s_path[i] = s_path[idx + i];
    }

    s_path_len = len;
    return 1U;
}

u16 Nav_GetPathLen(void)
{
    return s_path_len;
}

u8 Nav_GetPathX(u16 i)
{
    if (i >= s_path_len)
    {
        return 0U;
    }
    return nav_cell_x(s_path[i]);
}

u8 Nav_GetPathY(u16 i)
{
    if (i >= s_path_len)
    {
        return 0U;
    }
    return nav_cell_y(s_path[i]);
}
