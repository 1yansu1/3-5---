#include "radar_app.h"
#include "radar_client.h"
#include "radar_uart_port.h"
#include "usart1.h"
#include "tick.h"

#include <stdio.h>
#include <string.h>

/* Radar node ID and work zone. Change these to match the radar setup. */
#define RADAR_APP_NODE_ID       1U
#define RADAR_APP_ZONE          1U
#define RADAR_APP_SCAN_ONCE     1

/* Text goes to the existing TJC serial screen (USART1). Keep lines short. */
static u8   s_have_state;
static u8   s_last_link;
static u8   s_last_ready;
static u8   s_scan_requested;
static u32  s_last_scan_try;
static char s_line[96];

static void radar_msg(const char *msg)
{
    USART1_SendTxt(msg);
}

static void on_hello(const radar_client_hello_t *h)
{
    if (h == 0)
    {
        return;
    }

    sprintf(s_line, "RADAR HELLO v%u.%u z%u",
            (unsigned)h->firmware_major,
            (unsigned)h->firmware_minor,
            (unsigned)h->pose.zone);
    radar_msg(s_line);
}

static void on_state(const radar_client_state_t *st)
{
    if (st == 0)
    {
        return;
    }

    s_have_state = 1U;

    if ((st->link_state != s_last_link) || (st->ready != s_last_ready))
    {
        s_last_link  = (u8)st->link_state;
        s_last_ready = st->ready ? 1U : 0U;

        sprintf(s_line, "RADAR LINK %u RDY %u Z%u",
                (unsigned)st->link_state,
                (unsigned)s_last_ready,
                (unsigned)st->selected_zone);
        radar_msg(s_line);
    }
}

static void on_persisted(const radar_client_persisted_state_t *p)
{
    if (p == 0)
    {
        return;
    }

    sprintf(s_line, "RADAR PERSIST v%u grid%u n%u",
            (unsigned)p->storage_version,
            p->grid_result_valid ? 1U : 0U,
            (unsigned)p->grid_count);
    radar_msg(s_line);
}

static void on_obstacles(const radar_client_obstacle_result_t *o)
{
    if (o == 0)
    {
        return;
    }

    if (o->obstacle_count == 0U)
    {
        radar_msg("RADAR OBS 0");
        return;
    }

    sprintf(s_line, "OBS %u x%d y%d g%u c%u",
            (unsigned)o->obstacle_count,
            (int)o->obstacles[0].x_mm,
            (int)o->obstacles[0].y_mm,
            (unsigned)o->obstacles[0].grid_id,
            (unsigned)o->obstacles[0].confidence_percent);
    radar_msg(s_line);
}

static void on_grid(const radar_client_grid_result_t *g)
{
    if (g == 0)
    {
        return;
    }

    if (g->count == 0U)
    {
        radar_msg("RADAR GRID 0");
    }
    else
    {
        sprintf(s_line, "GRID %u id0 %u",
                (unsigned)g->count,
                (unsigned)g->grid_ids[0]);
        radar_msg(s_line);
    }
}

static void on_error(const radar_client_error_t *e)
{
    if (e == 0)
    {
        return;
    }

    sprintf(s_line, "RADAR ERR k%u op%u c%u",
            (unsigned)e->kind,
            (unsigned)e->operation,
            (unsigned)e->code);
    radar_msg(s_line);
}

void Radar_AppInit(void)
{
    radar_client_callbacks_t cb;

    memset(&cb, 0, sizeof(cb));
    cb.hello      = on_hello;
    cb.state      = on_state;
    cb.persisted  = on_persisted;
    cb.obstacles  = on_obstacles;
    cb.grid       = on_grid;
    cb.error      = on_error;

    RadarUartPort_Init();

    RadarClient_Init(&cb, RADAR_APP_NODE_ID);
    (void)RadarClient_RequestSelectZone(RADAR_APP_ZONE);

    s_last_link     = 0xFFU;
    s_last_ready    = 0xFFU;
    s_scan_requested = 0U;
    s_last_scan_try = Tick_Get();

    radar_msg("RADAR INIT");
}

void Radar_AppTask(void)
{
    radar_client_request_result_t r;

    RadarClient_Poll();

#if RADAR_APP_SCAN_ONCE
    if ((s_have_state != 0U) &&
        (RadarClient_IsReady() != false) &&
        (RadarClient_IsBusy() == false) &&
        (s_scan_requested == 0U))
    {
        if (Tick_Elapsed(s_last_scan_try) >= 500U)
        {
            s_last_scan_try = Tick_Get();
            r = RadarClient_RequestScanOnce();
            if (r == RADAR_CLIENT_REQUEST_ACCEPTED)
            {
                s_scan_requested = 1U;
                radar_msg("RADAR SCAN ONCE");
            }
            else
            {
                sprintf(s_line, "RADAR SCAN REQ %u", (unsigned)r);
                radar_msg(s_line);
            }
        }
    }
#endif
}
