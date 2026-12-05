#ifndef SYSTEM_INSTANCE_H
#define SYSTEM_INSTANCE_H

#include "CAN_driver.h"
#include "DMMotor.h"
#include "arm.h"
#include "host.h"
#include "LKMotor.h"
#include "RSMotor.h"
#include "RMMotor.h"
#include "monitor.h"
#include "queue.h"
#include "referee.h"
#include "remote_control.h"
#include "semphr.h"
#include "task.h"
#include "uart_driver.h"

/* 实例按层分段，从底到顶：通信 -> ipc -> 电机 -> 模块 -> task
 * 各层的创建与绑定在同目录的 comm_init、ipc_init、motor_init、module_init、task_init */

/*--------------------------------------通信实例--------------------------------------*/
#define SYSTEM_CAN_INSTANCE_COUNT     3U
#define SYSTEM_UART_INSTANCE_COUNT    8U

enum {
    SYSTEM_CAN1_INDEX = 0U,
    SYSTEM_CAN2_INDEX,
    SYSTEM_CAN3_INDEX
};

enum {
    SYSTEM_UART5_INDEX = 0U,
    SYSTEM_UART7_INDEX,
    SYSTEM_UART1_INDEX,
    SYSTEM_UART2_INDEX,
    SYSTEM_UART3_INDEX,
    SYSTEM_UART10_INDEX,
    SYSTEM_UART8_INDEX,
    SYSTEM_UART9_INDEX
};

extern CanInstance_t can_instances[SYSTEM_CAN_INSTANCE_COUNT];
extern QueueSetHandle_t transmit_can_queues;
extern UartInstance_t uart_instances[SYSTEM_UART_INSTANCE_COUNT];
/* 协议解析器挂在 UART 口上，属于通信层 */
extern Referee_t referee_receiver;
extern RC_Remote_t rc_receiver;

/*--------------------------------------ipc 实例--------------------------------------*/
/* 告警音：MonitorTask 状态变化时写 buzzer_alert_on 并释放信号量，MusicTask 取到后开关蜂鸣器 */
extern SemaphoreHandle_t buzzer_alert_sem;
extern volatile uint8_t buzzer_alert_on;

/*--------------------------------------电机实例--------------------------------------*/
/* 六轴臂 J0~J5：J0 在 CAN3，J1~J2 在 CAN2，J3~J5 在 CAN1 */
extern LKMotor_t armJ0Motor;    /* 大 Yaw，MG8016-i6 */
extern RSMotor_t armJ1Motor;    /* 大 Pitch，RS04 */
extern RSMotor_t armJ2Motor;    /* 小 Pitch，RS03 */
extern DMMotor_t armJ3Motor;    /* RollB，DM-J4340 */
extern DMMotor_t armJ4Motor;    /* PitchF，DM-J4310 */
extern DMMotor_t armJ5Motor;    /* RollF，DM-J4310 */
extern DMMotor_t armGripperMotor; /* TCP 夹爪，DM-J4310 */

/*--------------------------------------模块实例--------------------------------------*/
extern Monitor_t systemMonitor;
extern Arm_t armInstance;
extern Host_t hostInstance;

/*--------------------------------------task 实例--------------------------------------*/
/* 参与心跳监控的任务，值即 monitorTasks（module_init.c）的下标
 * 新增模块任务加在 SYSTEM_TASK_COUNT 之前，并同步 monitorTasks 和对应的 MonitorHeartbeat_t */
typedef enum {
    SYSTEM_TASK_CAN_TRANSMIT = 0U,
    SYSTEM_TASK_UART_TRANSMIT,
    SYSTEM_TASK_ARM,
    SYSTEM_TASK_COUNT
} SystemTaskId_t;

extern MonitorHeartbeat_t can_tx_heartbeat;
extern MonitorHeartbeat_t uart_tx_heartbeat;
extern MonitorHeartbeat_t arm_heartbeat;

extern TaskHandle_t MonitorTaskHandle;
extern TaskHandle_t CanTransmitTaskHandle;
extern TaskHandle_t UartTransmitTaskHandle;
extern TaskHandle_t ArmTaskHandle;
extern TaskHandle_t MusicTaskHandle;

#endif
