#include "system_comm.h"

#include "CAN_driver.h"
#include "FreeRTOS.h"
#include "system_define.h"
#include "system_instance.h"

/* UART 发送：每个口绑定的发送回调在任务里整理数据并发出，没绑的口跳过。 */
void Comm_ProcessUartTransmit(void)
{
    for (uint8_t i = 0U; i < SYSTEM_UART_INSTANCE_COUNT; ++i) {
        UART_DispatchTx(&uart_instances[i]);
    }
}

/* 各模块把 CAN 帧放进发送队列，这里取出来发出去；发送失败由 CAN 驱动自己计数。 */
void Comm_ProcessCanTransmit(void)
{
    CanTxFrame_t frame;
    QueueSetMemberHandle_t ready = xQueueSelectFromSet(
        transmit_can_queues, pdMS_TO_TICKS(TASK_CAN_TRANSMIT_PERIOD_MS));

    while (ready != NULL) {
        if (xQueueReceive(ready, &frame, 0U) == pdPASS) {
            (void)BSP_CAN_SendStandard(frame.can, frame.id, frame.data, frame.length);
        }
        ready = xQueueSelectFromSet(transmit_can_queues, 0U);
    }
}
