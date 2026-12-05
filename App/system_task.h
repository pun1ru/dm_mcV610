#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

/* 所有任务都在 system_task.c，每个任务只有循环：取数据、调用处理函数、发心跳、延时
 * 初始化、回调定义和数据处理都在对应的 init 文件里 */

/* 基础任务 */
void MonitorTask(void *argument);
void CanTransmitTask(void *argument);
void UartTransmitTask(void *argument);

/* 音乐任务：蜂鸣器只由它操作，监控任务通过信号量通知它开关告警音 */
void MusicTask(void *argument);

/* 模块任务 */
void ArmTask(void *argument);

#endif
