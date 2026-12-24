#include "system_instance.h"

#include "system_define.h"

/*--------------------------------------通信实例--------------------------------------*/
CanInstance_t can_instances[SYSTEM_CAN_INSTANCE_COUNT];
QueueSetHandle_t transmit_can_queues;
UartInstance_t uart_instances[SYSTEM_UART_INSTANCE_COUNT];

Referee_t referee_receiver;
RemoteReceiver_t remoteReceiver;

/*--------------------------------------ipc 实例--------------------------------------*/
QueueHandle_t robotChassisQueue;
QueueHandle_t insMsgQueue;

/*--------------------------------------模块实例--------------------------------------*/
RMMotor_t krabWheelMotors[KRAB_WHEEL_COUNT];
DMMotor_t krabJointMotors[KRAB_WHEEL_COUNT];
Krab_t krabInstance;
B2B_t b2bInstance;
INS_t board_ins;
Monitor_t systemMonitor;
Robot_t robotInstance;

/*--------------------------------------任务实例--------------------------------------*/
MonitorHeartbeat_t can_tx_heartbeat;
MonitorHeartbeat_t uart_tx_heartbeat;
MonitorHeartbeat_t robot_heartbeat;
MonitorHeartbeat_t krab_heartbeat;
MonitorHeartbeat_t ins_heartbeat;

TaskHandle_t MonitorTaskHandle;
TaskHandle_t CanTransmitTaskHandle;
TaskHandle_t UartTransmitTaskHandle;
TaskHandle_t RobotTaskHandle;
TaskHandle_t KrabChassisTaskHandle;
TaskHandle_t INSTaskHandle;
