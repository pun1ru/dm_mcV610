#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

/* 周期任务完成本轮业务后上报监控心跳。 */
void MonitorTask(void *argument);
void CanTransmitTask(void *argument);
void UartTransmitTask(void *argument);
void RobotTask(void *argument);
void KrabChassisTask(void *argument);
void INS_Task(void *argument);

#endif
