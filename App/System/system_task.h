#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

/* 通用模板创建监控、CAN 发送、UART 发送和 Robot 四个内核任务。
 * 具体应用模块可以在自己的应用中继续创建任务并注册 monitor 配置，
 * 每轮业务完成后用对应的 MonitorHeartbeat_t 令牌上报心跳。 */
void MonitorTask(void *argument);
void CanTransmitTask(void *argument);
void UartTransmitTask(void *argument);
void RobotTask(void *argument);

#endif
