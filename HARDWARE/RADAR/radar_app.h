#ifndef RADAR_APP_H
#define RADAR_APP_H

#include "sys.h"

void Radar_AppInit(void);
void Radar_AppTask(void);
/* Select radar work zone (1 = start zone 1, 2 = start zone 2). */
void Radar_AppSelectZone(u8 zone);

/* Request one locked scan; returns 1 if accepted, 0 if radar not ready/busy. */
u8   Radar_AppRequestScan(void);
/* Returns 1 once the requested scan finished (success or failure). */
u8   Radar_AppScanFinished(void);
/* Abort the waiting scan after timeout (sends STOP and updates screen). */
void Radar_AppScanAbort(void);
/* Redraw the last obstacle grid result on the TJC screen. */
void Radar_AppRedrawResult(void);
/* Obstacle grid cell count from the last completed scan. */
u8   Radar_AppGridCount(void);

#endif
