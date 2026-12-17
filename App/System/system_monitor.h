#ifndef SYSTEM_MONITOR_H
#define SYSTEM_MONITOR_H

#include "monitor.h"

void SystemMonitor_OnTaskEvent(
    MonitorEvent_t event,
    const MonitorTaskConfig_t *config,
    const MonitorTaskStatus_t *status,
    void *context);
void SystemMonitor_Poll(void);

#endif
