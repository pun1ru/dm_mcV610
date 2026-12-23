#include "system_comm.h"
#include "fdcan.h"
#include <string.h>

#include "CAN_driver.h"
#include "FreeRTOS.h"
#include "system_define.h"
#include "system_instance.h"

/* CAN3 bench heartbeat: standard FD+BRS, 0x22F, 10 Hz, little endian. */
#define B2B_TEST_ENABLE 1U
#if B2B_TEST_ENABLE
volatile uint32_t b2b_test_tx_ok, b2b_test_tx_fail;
static void B2B_TestPoll(void)
{
    static uint32_t last_ms;
    static uint16_t seq;
    const uint32_t now = HAL_GetTick();
    if (now - last_ms < 100U) return;
    last_ms = now;
    uint8_t data[8] = {0xA5U, 0x5AU};
    memcpy(data + 2, &seq, sizeof(seq));
    memcpy(data + 4, &now, sizeof(now));
    ++seq;
    if (BSP_CAN_SendFDStandard(&hfdcan3, 0x22FU, data, sizeof(data), 1U) == 0U)
        ++b2b_test_tx_ok;
    else
        ++b2b_test_tx_fail;
}
#endif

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
#if B2B_TEST_ENABLE
    B2B_TestPoll();
#endif
    CanTxFrame_t frame;
    QueueSetMemberHandle_t ready = xQueueSelectFromSet(
        transmit_can_queues, pdMS_TO_TICKS(TASK_CAN_TRANSMIT_PERIOD_MS));

    while (ready != NULL) {
        if (xQueueReceive(ready, &frame, 0U) == pdPASS) {
            (void)BSP_CAN_SendFrame(&frame);
        }
        ready = xQueueSelectFromSet(transmit_can_queues, 0U);
    }
}
