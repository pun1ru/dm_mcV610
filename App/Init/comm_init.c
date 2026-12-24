#include "system_init.h"

#include "CAN_driver.h"
#include "FreeRTOS.h"
#include "fdcan.h"
#include "referee.h"
#include "remote_control.h"
#include "system_define.h"
#include "system_instance.h"
#include "usart.h"

#include <string.h>

/*--------------------------------------登记--------------------------------------*/
/* 只有发送走队列集；接收在 CAN 中断里直接分发，没有接收队列 */
static void CANQueueSetsInit(void)
{
    transmit_can_queues = xQueueCreateSet((UBaseType_t)SYSTEM_CAN_INSTANCE_COUNT * (UBaseType_t)CAN_TX_QUEUE_LENGTH);

    for (uint8_t i = 0U; i < SYSTEM_CAN_INSTANCE_COUNT; ++i) {
        xQueueAddToSet(can_instances[i].tx_queue, transmit_can_queues);
    }
}

static void Comm_CanRegister(void)
{
    memset(can_instances, 0, sizeof(can_instances));

    can_instances[SYSTEM_CAN1_INDEX].can = &hfdcan1;
    can_instances[SYSTEM_CAN1_INDEX].rx_fifo = FDCAN_RX_FIFO0;

    can_instances[SYSTEM_CAN2_INDEX].can = &hfdcan2;
    can_instances[SYSTEM_CAN2_INDEX].rx_fifo = FDCAN_RX_FIFO1;

    can_instances[SYSTEM_CAN3_INDEX].can = &hfdcan3;
    can_instances[SYSTEM_CAN3_INDEX].rx_fifo = FDCAN_RX_FIFO1;

    CAN_RegisterInstances(can_instances, SYSTEM_CAN_INSTANCE_COUNT);
    CANTransmit_QueueInit();
    CANQueueSetsInit();
}

static void UARTRegister(UartInstance_t *uart, UART_HandleTypeDef *huart)
{
    memset(uart, 0, sizeof(*uart));
    uart->huart = huart;
    UART_Register(uart);
}

static void Comm_UartRegister(void)
{
    UARTRegister(&uart_instances[SYSTEM_UART5_INDEX], &huart5);
    UARTRegister(&uart_instances[SYSTEM_UART7_INDEX], &huart7);
    UARTRegister(&uart_instances[SYSTEM_UART1_INDEX], &huart1);
    UARTRegister(&uart_instances[SYSTEM_UART2_INDEX], &huart2);
    UARTRegister(&uart_instances[SYSTEM_UART3_INDEX], &huart3);
    UARTRegister(&uart_instances[SYSTEM_UART10_INDEX], &huart10);

    /* 协议解析器挂在 UART 口上，接收在串口中断里直接解析；没绑解析器的口收到的包直接丢弃 */
    Referee_Init(&referee_receiver);
    RC_Init(&rc_receiver);
    //这种全局用的数据直接在这里绑定，各自模块用的自己绑定，类似can电机回调
    (void)RC_Remote_BindUart(&rc_receiver, &uart_instances[SYSTEM_UART5_INDEX]);
    (void)Referee_BindUart(&referee_receiver, &uart_instances[SYSTEM_UART1_INDEX]);

    /* 调试输出挂在 UART 口的发送侧，由 UART 发送任务按周期触发；暂定 HUART10 */
    const DebugConfig_t debug_config =
    {
        .comm = {.msg_queue = debugMsgQueue},
        .param = {.channel_count = DEBUG_CHANNEL_COUNT},
    };
    Debug_Init(&debug_sender, &debug_config);
    (void)Debug_BindUart(&debug_sender, &uart_instances[SYSTEM_UART10_INDEX]);
}

void Comm_Register(void)
{
    Comm_CanRegister();
    Comm_UartRegister();
}

void Comm_Start(void)
{
    BSP_CAN_Start();
    for (uint8_t i = 0U; i < SYSTEM_UART_INSTANCE_COUNT; ++i) {
        UART_StartReceiveEx(&uart_instances[i]);
    }
}

/*--------------------------------------数据处理--------------------------------------*/
