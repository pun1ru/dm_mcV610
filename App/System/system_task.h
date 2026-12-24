#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

/* 所有任务都在 system_task.c，每个任务只有循环：取数据、调用处理函数、发心跳、延时
 * 初始化放在 Init，通信和监控处理分别放在 system_comm、system_monitor */

/* 基础任务 */
void MonitorTask(void *argument);
void CanTransmitTask(void *argument);
void UartTransmitTask(void *argument);

/* 模块任务 */
void INS_Task(void *argument);
void GimbalTask(void *argument);
void ShooterTask(void *argument);
void StateTask(void *argument);

#endif
