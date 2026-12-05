#include "ipc_init.h"

#include "system_instance.h"

//模块间使用队列通信，都是单个元素，新增队列在 ipc 实例层声明后在这里创建
void Ipc_Init(void)
{
    buzzer_alert_sem = xSemaphoreCreateBinary();
}
