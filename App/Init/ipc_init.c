#include "system_init.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "main.h"
#include "system_define.h"
#include "system_instance.h"

//模块间使用队列通信，都是单个元素，新增队列在 ipc 实例层声明后在这里创建
SemaphoreHandle_t imuReadySemaphore;
void Ipc_Init(void)
{
    insMsgQueue = xQueueCreate(IPC_INS_MSG_QUEUE_LENGTH, sizeof(INSMsg_t));
    configASSERT(insMsgQueue != NULL);
    robotChassisQueue = xQueueCreate(IPC_ROBOT_CHASSIS_QUEUE_LENGTH, sizeof(RobotChassisMail_t));
    configASSERT(robotChassisQueue != NULL);
    imuReadySemaphore = xSemaphoreCreateBinary();
    configASSERT(imuReadySemaphore != NULL);
}

/* BMI088 数据就绪只负责唤醒 INSTask，SPI 读取和姿态解算留在任务上下文。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (GPIO_Pin == GYRO_INT_Pin && imuReadySemaphore != NULL) {
        (void)xSemaphoreGiveFromISR(imuReadySemaphore, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}
