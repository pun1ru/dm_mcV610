#include "system_instance.h"

#include "system_define.h"

/*--------------------------------------通信实例--------------------------------------*/
CanInstance_t can_instances[SYSTEM_CAN_INSTANCE_COUNT];
QueueSetHandle_t transmit_can_queues;
UartInstance_t uart_instances[SYSTEM_UART_INSTANCE_COUNT];

Referee_t referee_receiver;
RC_Remote_t rc_receiver;

/*--------------------------------------模块实例--------------------------------------*/
Monitor_t systemMonitor;
Station_t systemStation;
Host_t hostInstance;

LKMotor_t stationJ0Motor;
LKMotor_t stationJ1Motor;
LKMotor_t stationJ2Motor;

/*--------------------------------------任务实例--------------------------------------*/
MonitorHeartbeat_t can_tx_heartbeat;
MonitorHeartbeat_t uart_tx_heartbeat;
MonitorHeartbeat_t station_heartbeat;

TaskHandle_t MonitorTaskHandle;
TaskHandle_t CanTransmitTaskHandle;
TaskHandle_t UartTransmitTaskHandle;
TaskHandle_t StationTaskHandle;
