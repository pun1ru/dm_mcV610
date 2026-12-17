#ifndef SYSTEM_INSTANCE_H
#define SYSTEM_INSTANCE_H

#include "CAN_driver.h"
#include "monitor.h"
#include "queue.h"
#include "referee.h"
#include "../../LibSE/Drivers/RC/remote_input.h"
#include "robot.h"
#include "task.h"
#include "uart_driver.h"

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
extern Referee_t referee_receiver;
extern RemoteReceiver_t remoteReceiver;

extern Monitor_t systemMonitor;
extern Robot_t robotInstance;
extern MonitorHeartbeat_t can_tx_heartbeat;
extern MonitorHeartbeat_t uart_tx_heartbeat;
extern MonitorHeartbeat_t robot_heartbeat;
extern TaskHandle_t MonitorTaskHandle;
extern TaskHandle_t CanTransmitTaskHandle;
extern TaskHandle_t UartTransmitTaskHandle;
extern TaskHandle_t RobotTaskHandle;

#endif
