#include "system_init.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "system_define.h"
#include "system_instance.h"

//模块间使用队列通信，都是单个元素，新增队列在 ipc 实例层声明后在这里创建
void Ipc_Init(void)
{
    insMsgQueue = xQueueCreate(IPC_INS_MSG_QUEUE_LENGTH, sizeof(INSMsg_t));
    configASSERT(insMsgQueue != NULL);
    robotChassisQueue = xQueueCreate(IPC_ROBOT_CHASSIS_QUEUE_LENGTH, sizeof(RobotChassisMail_t));
    configASSERT(robotChassisQueue != NULL);
}
