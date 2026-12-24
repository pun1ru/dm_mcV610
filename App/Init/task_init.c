#include "system_init.h"

#include "FreeRTOS.h"
#include "bsp_buzzer.h"
#include "system_define.h"
#include "system_instance.h"
#include "system_task.h"
#include "task.h"

/* 初始化分层，顺序不能换：
 * 基础 -> 任务间队列 -> 登记通信口（只登记不启动）-> 电机 -> 模块（绑定电机反馈）-> 创建任务 -> 最后启动通信
 * 回调和绑定在 CAN 中断、UART 接收打开之前就位，不会有帧落进空回调
 * 各层的实现在同目录的 base_init、ipc_init、comm_init、motor_init、module_init */

/*--------------------------------------任务--------------------------------------*/
/* 监控任务第一个创建，其余任务发心跳时它的句柄已经有值 */
static void Board_TaskCreate(void)
{
    xTaskCreate(MonitorTask, "MonitorTask", TASK_MONITOR_STACK_SIZE, NULL,
                TASK_MONITOR_PRIORITY, &MonitorTaskHandle);
    xTaskCreate(CanTransmitTask, "CanTransmitTask", TASK_CAN_TRANSMIT_STACK_SIZE, NULL,
                TASK_CAN_TRANSMIT_PRIORITY, &CanTransmitTaskHandle);
    xTaskCreate(UartTransmitTask, "UartTransmitTask", TASK_UART_TRANSMIT_STACK_SIZE, NULL,
                TASK_UART_TRANSMIT_PRIORITY, &UartTransmitTaskHandle);
    xTaskCreate(RobotTask, "RobotTask", TASK_ROBOT_STACK_SIZE, NULL,
                TASK_ROBOT_PRIORITY, &RobotTaskHandle);
    const BaseType_t created = xTaskCreate(KrabChassisTask, "KrabChassisTask", TASK_KRAB_STACK_SIZE,
                                          NULL, TASK_KRAB_PRIORITY, &KrabChassisTaskHandle);
    configASSERT(created == pdPASS);
    const BaseType_t ins_created = xTaskCreate(INS_Task, "INSTask", TASK_INS_STACK_SIZE,
                                               NULL, TASK_INS_PRIORITY, &INSTaskHandle);
    configASSERT(ins_created == pdPASS);
}

/*--------------------------------------入口--------------------------------------*/
void Board_Init(void)
{
    Base_Init();
    Ipc_Init();
    Comm_Register();
    Motor_Init();
    Module_Init();
    Robot_Init(&robotInstance);
    Board_TaskCreate();
    Comm_Start();
}

void InitTask(void *argument)
{
    (void)argument;
    Board_Init();
    /* 蜂鸣含 vTaskDelay，不能放进临界区 */
    Buzzer_BeepOnce();
    vTaskDelete(NULL);
}
