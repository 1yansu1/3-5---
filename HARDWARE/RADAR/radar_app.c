#include "radar_app.h"
#include "radar_client.h"
#include "radar_uart_port.h"
#include "usart1.h"
#include "tick.h"
#include "nav_astar.h"
#include "app_config.h"

#include <stdio.h>
#include <string.h>

/* Radar node ID and work zone. Zone 1 is calibrated for start zone 1. */
#define RADAR_APP_NODE_ID       1U
#define RADAR_APP_ZONE          1U

/* 雷达默认方格布局：5x5 均分，每格 480mm（上位机可以改布局，改过的话这里要同步）。
   雷达坐标 -> 我们地图坐标是 180° 旋转：
       our_x = 2400 - radar_x,  our_y = 2400 - radar_y
   注意方格编号的排列：编号/5 是雷达 X 方向的行（上位机地图的竖轴），
   行内蛇形的那一维才是雷达 Y（上位机地图的横轴）：
       20 21 22 23 24
       19 18 17 16 15
       10 11 12 13 14
        9  8  7  6  5
        0  1  2  3  4
   换算到我们地图（上北下南 x 右 y 下）后：
       0/4 是启停区2/1，2=二维码，10=粗加工区，14=原料区，22=暂存区，
       12=场地中心，6/8/16/18 是四个固定黄色方块。 */
#define RADAR_GRID_SIDE         5U
#define RADAR_GRID_CELL_MM      480

/* 雷达固定/停靠点方格，不当作动态障碍加入 A*：
   - 0/4：启停区2 / 启停区1（含回启停区的终点格子），不能封；
   - 6/8/16/18：四个固定黄色方块，我们静态地图已经建过障碍；
   - 2/10/14/22：二维码/粗加工区/原料区/暂存区四个停靠点所在主格。
   注意 21、23 等格子仍按真实障碍处理，放障碍物时要正常绕行。 */
static const u8 s_radar_fixed_grids[] = {
    0U, 2U, 4U, 6U, 8U, 10U, 14U, 16U, 18U, 22U
};

static volatile u8 s_scan_done;      /* 1 = grid result received */
static volatile u8 s_scan_failed;    /* 1 = scan request failed/timeout */
static volatile u8 s_scan_active;    /* 1 = waiting for grid result */
static volatile u8 s_grid_count;     /* raw obstacle grid cell count from radar */
static u8 s_grid_ids[RADAR_CLIENT_MAX_GRID_IDS];
static u8 s_grid_valid;
static u8 s_stop_on_startup;
static u8 s_stop_after_scan;
static u8 s_want_zone = RADAR_APP_ZONE;
static u8 s_zone_pending;
static char s_screen_txt[160];
static u8 s_screen_valid;

/* 往串口屏文本控件写一行状态；内容没变就不重复发，避免刷屏。 */
static void radar_screen_set(const char *txt)
{
    if ((s_screen_valid != 0U) && (strcmp(s_screen_txt, txt) == 0))
    {
        return;
    }
    strncpy(s_screen_txt, txt, sizeof(s_screen_txt) - 1U);
    s_screen_txt[sizeof(s_screen_txt) - 1U] = '\0';
    s_screen_valid = 1U;
    USART1_SendTxt(s_screen_txt);
}

static u8 radar_grid_is_fixed(u8 id)
{
    u8 i;

    for (i = 0U; i < (u8)(sizeof(s_radar_fixed_grids) / sizeof(s_radar_fixed_grids[0])); i++)
    {
        if (s_radar_fixed_grids[i] == id)
        {
            return 1U;
        }
    }
    return 0U;
}

/* 把一个雷达方格编号（0~24）换算成我们地图上的矩形区域，标成雷达障碍。 */
static void radar_block_grid(u8 id)
{
    u8  row;
    u8  idx;
    u8  col;
    s16 rx0;
    s16 rx1;
    s16 ry0;
    s16 ry1;
    s16 x0;
    s16 x1;
    s16 y0;
    s16 y1;
    s16 clear_mm = (s16)NAV_RADAR_GRID_CLEAR_MM;

    if (id >= (u8)(RADAR_GRID_SIDE * RADAR_GRID_SIDE))
    {
        return;
    }

    /* 行号(编号/5)对应雷达 X，蛇形列号对应雷达 Y。 */
    row = (u8)(id / RADAR_GRID_SIDE);
    idx = (u8)(id % RADAR_GRID_SIDE);
    /* 偶数行（0、2、4）沿 +Y 从左到右，奇数行从右到左蛇形。 */
    col = ((row & 1U) == 0U) ? idx : (u8)((RADAR_GRID_SIDE - 1U) - idx);

    rx0 = (s16)((u16)row * RADAR_GRID_CELL_MM);
    rx1 = (s16)((u16)(row + 1U) * RADAR_GRID_CELL_MM);
    ry0 = (s16)((u16)col * RADAR_GRID_CELL_MM);
    ry1 = (s16)((u16)(col + 1U) * RADAR_GRID_CELL_MM);

    /* 雷达坐标 -> 我们地图坐标（180° 旋转） */
    x0 = (s16)(NAV_FIELD_MM - rx1);
    x1 = (s16)(NAV_FIELD_MM - rx0);
    y0 = (s16)(NAV_FIELD_MM - ry1);
    y1 = (s16)(NAV_FIELD_MM - ry0);

    /* 整个方格按障碍处理，四周再留 NAV_RADAR_GRID_CLEAR_MM 车体余量 */
    Nav_AddRadarObstacleRectMM((s16)(x0 - clear_mm), (s16)(y0 - clear_mm),
                               (s16)(x1 + clear_mm), (s16)(y1 + clear_mm));
}

static void radar_apply_grids(const u8 *ids, u8 count)
{
    u8 i;
    u8 n;

    if (count > RADAR_CLIENT_MAX_GRID_IDS)
    {
        count = RADAR_CLIENT_MAX_GRID_IDS;
    }

    Nav_ClearRadarObstacles();
    n = 0U;
    s_grid_valid = 1U;

    /* 固定黄色方块(6/8/16/18)和雷达里设成无视障碍的功能区(2/10/14/22)
       不显示、不计数、也不加入动态障碍，只看真正需要绕开的障碍方格。 */
    for (i = 0U; i < count; i++)
    {
        u8 id = ids[i];
        if (id >= (u8)(RADAR_GRID_SIDE * RADAR_GRID_SIDE))
        {
            continue;
        }
        if (radar_grid_is_fixed(id) != 0U)
        {
            continue;
        }
        if (n < RADAR_CLIENT_MAX_GRID_IDS)
        {
            s_grid_ids[n] = id;
            n++;
        }
        radar_block_grid(id);
    }
    for (i = n; i < RADAR_CLIENT_MAX_GRID_IDS; i++)
    {
        s_grid_ids[i] = 0xFFU;
    }
    s_grid_count = n;
}

/* 屏上显示障碍方格：第一行 GRID 数量，下面按每行最多 8 个字符自动换行列方格号。
   TJC 文本控件用字面量 \r 换行（USART1_SendTxt 原样发，屏会解释成换行）。 */
static void radar_show_grid_result(void)
{
    static char buf[160];
    u16 pos = 0U;
    u8  n = s_grid_count;
    u8  i;
    u8  line_len = 0U;

    if (n == 0U)
    {
        radar_screen_set("GRID 0");
        return;
    }

    pos = (u16)sprintf(buf, "GRID %u", (unsigned)n);
    /* 数量和方格号分两行，避免一行太长显示不全 */
    buf[pos++] = '\\';
    buf[pos++] = 'r';
    buf[pos] = '\0';

    for (i = 0U; i < n; i++)
    {
        char tok[4];
        u8   tlen;
        u8   need;

        tlen = (u8)sprintf(tok, "%u", (unsigned)s_grid_ids[i]);
        need = (u8)(tlen + ((line_len > 0U) ? 1U : 0U));

        /* 超过一行宽度就换行，不把数字截断 */
        if ((line_len > 0U) && ((u16)line_len + need > 8U))
        {
            if (pos >= (sizeof(buf) - 3U))
            {
                break;
            }
            buf[pos++] = '\\';
            buf[pos++] = 'r';
            line_len = 0U;
            need = tlen;
        }

        if (line_len > 0U)
        {
            if (pos >= (sizeof(buf) - 2U))
            {
                break;
            }
            buf[pos++] = ',';
            line_len++;
        }

        if ((pos + tlen) >= (sizeof(buf) - 1U))
        {
            break;
        }
        memcpy(&buf[pos], tok, tlen);
        pos = (u16)(pos + tlen);
        line_len = (u8)(line_len + tlen);
    }

    buf[pos] = '\0';
    radar_screen_set(buf);
}

static void on_hello(const radar_client_hello_t *h)
{
    (void)h;
}

static void on_state(const radar_client_state_t *st)
{
    (void)st;
}

static void on_persisted(const radar_client_persisted_state_t *p)
{
    if (p == 0)
    {
        return;
    }
    if (s_scan_active != 0U)
    {
        return;
    }
    /* 雷达 Flash 里保存过上次“扫描障碍所在方格”的结果：先拿来用，
       这样就算这次主动扫描还没做/失败，也知道上一次的障碍方格。 */
    if (p->grid_result_valid != false)
    {
        radar_apply_grids(p->grid_ids, p->grid_count);
        radar_show_grid_result();
    }
}

static void on_obstacles(const radar_client_obstacle_result_t *o)
{
    (void)o;
}

/* “扫描障碍所在方格”的最终结果：grid_ids[0..count-1] 就是障碍方格编号，
   count=0 也是有效结果，表示本次没有扫到障碍方格。 */
static void on_grid(const radar_client_grid_result_t *g)
{
    if (g == 0)
    {
        return;
    }
    if (s_scan_active == 0U)
    {
        return;
    }

    radar_apply_grids(g->grid_ids, g->count);
    s_scan_done   = 1U;
    s_scan_failed = 0U;
    s_scan_active = 0U;
    s_stop_after_scan = 1U;
    radar_show_grid_result();
}

static void on_error(const radar_client_error_t *e)
{
    if (e == 0)
    {
        return;
    }
    if (s_scan_active != 0U)
    {
        char buf[16];

        s_scan_failed = 1U;
        s_scan_active = 0U;
        s_stop_after_scan = 1U;
        /* 显示错误类别：1=雷达拒绝 2=协议 3=超时 4=串口 5=队列 6=坏帧 7=断链 */
        sprintf(buf, "SCAN E%u", (unsigned)e->kind);
        radar_screen_set(buf);
    }
}

void Radar_AppInit(void)
{
    radar_client_callbacks_t cb;

    memset(&cb, 0, sizeof(cb));
    cb.hello     = on_hello;
    cb.state     = on_state;
    cb.persisted = on_persisted;
    cb.obstacles = on_obstacles;
    cb.grid      = on_grid;
    cb.error     = on_error;

    s_scan_done   = 0U;
    s_scan_failed = 0U;
    s_scan_active = 0U;
    s_grid_count  = 0U;
    s_grid_valid  = 0U;
    s_stop_on_startup = 1U;
    s_stop_after_scan = 0U;
    s_want_zone      = RADAR_APP_ZONE;
    s_zone_pending   = 0U;
    memset(s_grid_ids, 0xFF, sizeof(s_grid_ids));
    s_screen_txt[0] = '\0';
    s_screen_valid  = 0U;

    RadarUartPort_Init();
    RadarClient_Init(&cb, RADAR_APP_NODE_ID);
    (void)RadarClient_RequestSelectZone(RADAR_APP_ZONE);
}

void Radar_AppSelectZone(u8 zone)
{
    if ((zone != RADAR_CLIENT_ZONE_1) && (zone != RADAR_CLIENT_ZONE_2))
    {
        return;
    }
    s_want_zone    = zone;
    s_zone_pending = 1U;
    /* 立即尝试提交；如果雷达正忙/未连接，Radar_AppTask 会继续重试 */
    (void)RadarClient_RequestSelectZone(zone);
    Nav_ClearRadarObstacles();
    s_grid_valid = 0U;
    s_grid_count = 0U;
}

void Radar_AppTask(void)
{
    RadarClient_Poll();

    /* 启停区1/2 切换：等雷达空闲时把选区请求发出去，直到确认选中目标区域 */
    if (s_zone_pending != 0U)
    {
        radar_client_state_t st;

        if (RadarClient_GetState(&st) != false)
        {
            if ((st.connected != false) && (st.ready != false) &&
                (st.selected_zone == s_want_zone))
            {
                s_zone_pending = 0U;
            }
            else if (RadarClient_IsBusy() == false)
            {
                (void)RadarClient_RequestSelectZone(s_want_zone);
            }
        }
    }

    /* 连上后先发一次 STOP，把雷达可能残留的持续扫描停掉；
       全程只在启停区扫描那一次，扫完再发一次 STOP。 */
    if ((s_stop_on_startup != 0U) && RadarClient_IsReady() &&
        (RadarClient_IsBusy() == false))
    {
        if (RadarClient_RequestStop() == RADAR_CLIENT_REQUEST_ACCEPTED)
        {
            s_stop_on_startup = 0U;
        }
    }
    if ((s_stop_after_scan != 0U) && (RadarClient_IsBusy() == false))
    {
        if (RadarClient_RequestStop() == RADAR_CLIENT_REQUEST_ACCEPTED)
        {
            s_stop_after_scan = 0U;
        }
    }
}

u8 Radar_AppRequestScan(void)
{
    radar_client_state_t st;
    radar_client_request_result_t r;

    (void)RadarClient_GetState(&st);

    if (RadarClient_IsReady() == false)
    {
        /* 屏上直接显示卡在哪一步：没连上还是连上了但区域/保存状态还没读完 */
        if (st.connected != false)
        {
            radar_screen_set("RADAR WAIT");
        }
        else
        {
            radar_screen_set("NO RADAR");
        }
        return 0U;
    }
    if (RadarClient_IsBusy() != false)
    {
        radar_screen_set("RADAR BUSY");
        return 0U;
    }

    s_scan_done   = 0U;
    s_scan_failed = 0U;
    s_scan_active = 1U;

    /* 用雷达的“扫描障碍所在方格（14 圈）”：CMD_SINGLE_MEASURE，只返回方格编号。 */
    r = RadarClient_RequestGridScan();
    if (r != RADAR_CLIENT_REQUEST_ACCEPTED)
    {
        s_scan_active = 0U;
        radar_screen_set("SCAN ERR");
        return 0U;
    }
    radar_screen_set("SCANNING");
    return 1U;
}

u8 Radar_AppScanFinished(void)
{
    return ((s_scan_done != 0U) || (s_scan_failed != 0U)) ? 1U : 0U;
}

void Radar_AppScanAbort(void)
{
    if (s_scan_active != 0U)
    {
        (void)RadarClient_RequestStop();
        s_scan_failed = 1U;
        s_scan_active = 0U;
        s_stop_after_scan = 0U;
        radar_screen_set("SCAN TMO");
    }
    /* 请求一直没被接受（雷达没 READY）时保留屏上的 NO RADAR / RADAR WAIT，
       不要再被 SCAN TMO 盖掉，方便看出是没连上还是选区/读状态没完成。 */
}

void Radar_AppRedrawResult(void)
{
    if (s_grid_valid != 0U)
    {
        s_screen_valid = 0U;   /* 强制重发一次，覆盖抓取调试行 */
        radar_show_grid_result();
    }
}

u8 Radar_AppGridCount(void)
{
    return (u8)s_grid_count;
}
