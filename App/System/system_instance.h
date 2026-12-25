#ifndef SYSTEM_INSTANCE_H
#define SYSTEM_INSTANCE_H

#include "CAN_driver.h"
#include "../../LibSE/Module/B2B/b2b.h"
#include "ins.h"
#include "monitor.h"
#include "krab.h"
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
extern QueueHandle_t robotChassisQueue;
extern QueueHandle_t insMsgQueue;
extern SemaphoreHandle_t imuReadySemaphore;

extern RMMotor_t krabWheelMotors[KRAB_WHEEL_COUNT];
extern DMMotor_t krabJointMotors[KRAB_WHEEL_COUNT];
extern const KrabPeriph_t krabPeriph; // 定义于 module_init.c，供 Motor_Init 共用
extern const KrabJointParam_t krabJointParam[KRAB_WHEEL_COUNT];
extern Krab_t krabInstance;
extern B2B_t b2bInstance;
extern INS_t board_ins;
extern Monitor_t systemMonitor;
extern Robot_t robotInstance;
extern MonitorHeartbeat_t can_tx_heartbeat;
extern MonitorHeartbeat_t uart_tx_heartbeat;
extern MonitorHeartbeat_t robot_heartbeat;
extern MonitorHeartbeat_t krab_heartbeat;
extern MonitorHeartbeat_t ins_heartbeat;
extern TaskHandle_t MonitorTaskHandle;
extern TaskHandle_t CanTransmitTaskHandle;
extern TaskHandle_t UartTransmitTaskHandle;
extern TaskHandle_t RobotTaskHandle;
extern TaskHandle_t KrabChassisTaskHandle;
extern TaskHandle_t INSTaskHandle;

#endif
