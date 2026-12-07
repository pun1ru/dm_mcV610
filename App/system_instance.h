#ifndef SYSTEM_INSTANCE_H
#define SYSTEM_INSTANCE_H

#include "CAN_driver.h"
#include "host.h"
#include "monitor.h"
#include "queue.h"
#include "referee.h"
#include "remote_control.h"
#include "station.h"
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
extern RC_Remote_t rc_receiver;

extern Monitor_t systemMonitor;
extern Station_t systemStation;
extern Host_t hostInstance;
extern LKMotor_t stationJ0Motor;
extern LKMotor_t stationJ1Motor;
extern LKMotor_t stationJ2Motor;
extern MonitorHeartbeat_t can_tx_heartbeat;
extern MonitorHeartbeat_t uart_tx_heartbeat;
extern MonitorHeartbeat_t station_heartbeat;
extern TaskHandle_t MonitorTaskHandle;
extern TaskHandle_t CanTransmitTaskHandle;
extern TaskHandle_t UartTransmitTaskHandle;
extern TaskHandle_t StationTaskHandle;

#endif
