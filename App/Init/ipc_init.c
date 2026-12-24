#include "system_define.h"
#include "system_init.h"
#include "system_instance.h"

//模块间使用队列通信，都是单个元素，新增队列在 ipc 实例层声明后在这里创建
void Ipc_Init(void)
{
    armCmdQueue = xQueueCreate(IPC_ARM_CMD_QUEUE_LENGTH, sizeof(ArmCmdMail_t));
    configASSERT(armCmdQueue != NULL);
}
