#include "system_comm.h"

#include "CAN_driver.h"
#include "FreeRTOS.h"
#include "system_define.h"
#include "system_instance.h"

/*--------------------------------------数据处理--------------------------------------*/
/* CAN、UART 接收都没有数据处理函数：CAN 中断（CAN_driver.c 的 CANReceive_FromIsr）读空 FIFO 后、
 * UART 中断（uart_driver.c 的 HAL_UARTEx_RxEventCallback）切换缓冲后，直接调绑定的回调 */

/* UART 发送：每个口绑定的发送回调在任务里整理数据并发出，没绑的口跳过 */
void Comm_ProcessUartTransmit(void)
{
    for (uint8_t i = 0U; i < SYSTEM_UART_INSTANCE_COUNT; ++i) {
        UART_DispatchTx(&uart_instances[i]);
    }
}

/* 各模块把 CAN 帧放进发送队列，这里取出来发出去；发送失败由 CAN 驱动自己计数 */
void Comm_ProcessCanTransmit(void)
{
    CanTxFrame_t frame;
    //can队列有帧就返回，最多等1ms
    QueueSetMemberHandle_t ready = xQueueSelectFromSet(
        transmit_can_queues, pdMS_TO_TICKS(TASK_CAN_TRANSMIT_PERIOD_MS));

    while (ready != NULL) {
        if (xQueueReceive(ready, &frame, 0U) == pdPASS) {
            (void)BSP_CAN_SendStandard(frame.can, frame.id, frame.data, frame.length);
        }
        ready = xQueueSelectFromSet(transmit_can_queues, 0U);//读空就退出
    }
}
