#include "system_instance.h"

#include "system_define.h"

/*--------------------------------------通信实例--------------------------------------*/
CanInstance_t can_instances[SYSTEM_CAN_INSTANCE_COUNT];
QueueSetHandle_t transmit_can_queues;

UartInstance_t uart_instances[SYSTEM_UART_INSTANCE_COUNT];

Referee_t referee_receiver;
RC_Remote_t rc_receiver;

/*--------------------------------------ipc 实例--------------------------------------*/
QueueHandle_t armCmdQueue;
ArmStateMachine_t armState;

/*--------------------------------------motor实例--------------------------------------*/
DMMotor_t armWaistMotor;
DMMotor_t armSupportMotor;
DMMotor_t armJ0Motor;
DMMotor_t armJ1Motor;
DMMotor_t armJ2Motor;
DMMotor_t armJ3Motor;
DMMotor_t armJ4Motor;
DMMotor_t armJ5Motor;
DMMotor_t armJ6Motor;
DMMotor_t armGripperMotor;
/*--------------------------------------module实例--------------------------------------*/
Monitor_t systemMonitor;
Arm_t armInstance;
B2B_t b2bInstance;
Host_t hostInstance;

/*--------------------------------------task 实例--------------------------------------*/
/* 顺序与 SystemTaskId_t 一致 */
MonitorHeartbeat_t systemTaskHeartbeat[SYSTEM_TASK_COUNT];

TaskHandle_t MonitorTaskHandle;
TaskHandle_t CanTransmitTaskHandle;
TaskHandle_t UartTransmitTaskHandle;
TaskHandle_t ArmTaskHandle;
TaskHandle_t StateTaskHandle;
