#ifndef SYSTEM_DEFINE_H
#define SYSTEM_DEFINE_H

#include <stdint.h>
#include "../../LibSE/Drivers/RC/remote_types.h"

#define SYSTEM_REMOTE_SOURCE         REMOTE_DT7
#define SYSTEM_CPU_FREQUENCY_MHZ      480U

/* 监控窗口与通信任务周期 */
#define TASK_MONITOR_PERIOD_MS        100U
#define TASK_MONITOR_LOOP_PERIOD_MS   2U
#define TASK_CAN_MONITOR_PERIOD_MS    6U
#define TASK_CAN_TRANSMIT_PERIOD_MS   1U//空闲时等待队列数据的超时时间，实际上是有数据入队列就发送
#define TASK_UART_TRANSMIT_PERIOD_MS  2U
#define TASK_ROBOT_PERIOD_MS          2U
#define TASK_KRAB_PERIOD_MS          2U
#define TASK_INS_PERIOD_MS            2U
/* 模块间队列长度，全部为单元素覆盖式 */
#define IPC_ROBOT_CHASSIS_QUEUE_LENGTH 1U
#define IPC_INS_MSG_QUEUE_LENGTH      1U
#define MONITOR_CAN_TX_TIMEOUT_MS     20U
#define MONITOR_UART_TX_TIMEOUT_MS    20U
#define MONITOR_ROBOT_TIMEOUT_MS      20U
#define MONITOR_KRAB_TIMEOUT_MS      20U
#define MONITOR_INS_TIMEOUT_MS        20U

/* 任务栈按 StackType_t 计，数值乘以 4 为字节数 */
#define TASK_MONITOR_STACK_SIZE       512U
#define TASK_INIT_STACK_SIZE          512U
#define TASK_CAN_TRANSMIT_STACK_SIZE  512U
#define TASK_UART_TRANSMIT_STACK_SIZE 256U
#define TASK_ROBOT_STACK_SIZE         512U
#define TASK_KRAB_STACK_SIZE          768U
#define TASK_INS_STACK_SIZE           512U

/* 监控和通信服务优先级高于普通应用任务，便于发现卡死并执行恢复 */
#define TASK_MONITOR_PRIORITY         6U
#define TASK_INIT_PRIORITY            7U
#define TASK_CAN_TRANSMIT_PRIORITY    5U
#define TASK_UART_TRANSMIT_PRIORITY   2U
#define TASK_ROBOT_PRIORITY           3U
#define TASK_KRAB_PRIORITY            4U
#define TASK_INS_PRIORITY             4U

#endif
