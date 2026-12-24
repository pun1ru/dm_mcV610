#ifndef SYSTEM_DEFINE_H
#define SYSTEM_DEFINE_H

#include <stdint.h>

#define SYSTEM_CPU_FREQUENCY_MHZ      480U
#define TASK_MONITOR_PERIOD_MS        100U
#define TASK_MONITOR_LOOP_PERIOD_MS   2U
#define TASK_CAN_MONITOR_PERIOD_MS    6U
//任务创建定义，新增模块任务往后加
//任务周期
#define TASK_CAN_TRANSMIT_PERIOD_MS   1U
#define TASK_UART_TRANSMIT_PERIOD_MS  2U
#define ARM_B2B_PAIR_WINDOW_MS        10U
#define ARM_B2B_TARGET_TIMEOUT_MS     100U
#define TASK_ARM_PERIOD_MS            2U
#define TASK_STATE_PERIOD_MS          2U
/* Monitor timeout: a task is LOST when no heartbeat arrives within this time */
#define MONITOR_CAN_TX_TIMEOUT_MS     20U
#define MONITOR_UART_TX_TIMEOUT_MS    20U
#define MONITOR_ARM_TIMEOUT_MS        20U
#define MONITOR_STATE_TIMEOUT_MS      20U
//任务的栈空间
#define TASK_MONITOR_STACK_SIZE       512U
#define TASK_INIT_STACK_SIZE          512U
#define TASK_CAN_TRANSMIT_STACK_SIZE  512U
#define TASK_UART_TRANSMIT_STACK_SIZE 256U
#define TASK_ARM_STACK_SIZE           1024U
#define TASK_STATE_STACK_SIZE         512U
//任务优先级
#define TASK_MONITOR_PRIORITY         6U
#define TASK_INIT_PRIORITY            7U
#define TASK_CAN_TRANSMIT_PRIORITY    5U
#define TASK_STATE_PRIORITY           4U
#define TASK_ARM_PRIORITY             3U
/* UART 发送是调试输出，优先级放在控制任务之下，不挤占控制 */
#define TASK_UART_TRANSMIT_PRIORITY   2U
#define IPC_ARM_CMD_QUEUE_LENGTH      1U
#define ARM_CMD_TIMEOUT_MS            10U

//上位机上报：UART 发送任务周期 2 ms，取 5 即每 10 ms 一帧 JOINT_STATE（100 Hz）
#define HOST_STATE_DIVIDER            5U

#endif
