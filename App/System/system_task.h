#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

void MonitorTask(void *argument);
void CanTransmitTask(void *argument);
void UartTransmitTask(void *argument);
void StateTask(void *argument);
void ArmTask(void *argument);

#endif
