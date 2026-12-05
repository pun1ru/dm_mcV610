#include "system_instance.h"

#include "system_define.h"

/*--------------------------------------通信实例--------------------------------------*/
CanInstance_t can_instances[SYSTEM_CAN_INSTANCE_COUNT];
QueueSetHandle_t transmit_can_queues;

UartInstance_t uart_instances[SYSTEM_UART_INSTANCE_COUNT];

Referee_t referee_receiver;
RC_Remote_t rc_receiver;

/*--------------------------------------ipc 实例--------------------------------------*/
SemaphoreHandle_t buzzer_alert_sem;
volatile uint8_t buzzer_alert_on;

/*--------------------------------------motor实例--------------------------------------*/
LKMotor_t armJ0Motor;
RSMotor_t armJ1Motor;
RSMotor_t armJ2Motor;
DMMotor_t armJ3Motor;
DMMotor_t armJ4Motor;
DMMotor_t armJ5Motor;
DMMotor_t armGripperMotor;

/*--------------------------------------module实例--------------------------------------*/
Monitor_t systemMonitor;
Arm_t armInstance;
Host_t hostInstance;

/*--------------------------------------task 实例--------------------------------------*/
/* 顺序与 SystemTaskId_t 一致 */
MonitorHeartbeat_t can_tx_heartbeat;
MonitorHeartbeat_t uart_tx_heartbeat;
MonitorHeartbeat_t arm_heartbeat;

TaskHandle_t MonitorTaskHandle;
TaskHandle_t CanTransmitTaskHandle;
TaskHandle_t UartTransmitTaskHandle;
TaskHandle_t ArmTaskHandle;
TaskHandle_t MusicTaskHandle;
