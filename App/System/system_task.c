#include "system_task.h"

#include "FreeRTOS.h"
#include "WS2812.h"
#include "system_monitor.h"
#include "bsp_timer.h"
#include "system_comm.h"
#include "system_define.h"
#include "system_instance.h"
#include "task.h"

#define TASK_MONITOR_EVALUATE_DIVIDER   (TASK_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_CAN_MONITOR_DIVIDER        (TASK_CAN_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_MONITOR_BREATHE_PERIOD_MS  2000U
#define TASK_MONITOR_BREATHE_GREEN      255U

/* 每个任务循环末尾发一次心跳 */
static void Task_Beat(SystemTaskId_t task)
{
    Monitor_Heartbeat(systemTaskHeartbeat[task]);
}

/* 周期任务统计一次循环的执行时间，不含 vTaskDelayUntil 的等待 */
static void Task_CycleBegin(SystemTaskId_t task)
{
    Monitor_CycleBegin(systemTaskHeartbeat[task]);
}

static void Task_CycleEnd(SystemTaskId_t task)
{
    Monitor_CycleEnd(systemTaskHeartbeat[task]);
}

/*--------------------------------------基础任务--------------------------------------*/
void MonitorTask(void *argument)
{
    TickType_t last_wake;
    TickType_t loop_period = pdMS_TO_TICKS(TASK_MONITOR_LOOP_PERIOD_MS);
    uint8_t evaluate_divider = 0U;
    uint8_t can_monitor_divider = 0U;

    (void)argument;
    last_wake = xTaskGetTickCount();
    WS2812_Breathe_Start(0U, TASK_MONITOR_BREATHE_GREEN, 0U, TASK_MONITOR_BREATHE_PERIOD_MS);

    for (;;)
    {
        Monitor_Collect(&systemMonitor);

        if (++can_monitor_divider >= TASK_CAN_MONITOR_DIVIDER)
        {
            can_monitor_divider = 0U;
            CAN_MonitorPoll();
        }

        if (++evaluate_divider >= TASK_MONITOR_EVALUATE_DIVIDER)
        {
            evaluate_divider = 0U;
            WS2812_Breathe_Update();
            (void)Monitor_Evaluate(&systemMonitor);
        }
        SystemMonitor_Poll();
        vTaskDelayUntil(&last_wake, loop_period);
        if ((TickType_t)(xTaskGetTickCount() - last_wake) >= loop_period)
        {
            last_wake = xTaskGetTickCount();
        }
    }
}

/* CAN、UART 接收在中断里直接分发，没有接收任务 */
void CanTransmitTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        Comm_ProcessCanTransmit();
        Task_Beat(SYSTEM_TASK_CAN_TRANSMIT);
    }
}

/* UART 发送和 CAN 发送分开：CAN 是队列里有帧就发，UART 发的是调试数据，按固定周期整理一帧发一次 */
void UartTransmitTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Task_CycleBegin(SYSTEM_TASK_UART_TRANSMIT);
        UART_MonitorPoll();
        Comm_ProcessUartTransmit();
        Task_CycleEnd(SYSTEM_TASK_UART_TRANSMIT);
        Task_Beat(SYSTEM_TASK_UART_TRANSMIT);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_UART_TRANSMIT_PERIOD_MS));
    }
}

/* 状态任务只读输入并发布整组指令，不操作 Arm 实例。 */
void StateTask(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        Task_CycleBegin(SYSTEM_TASK_STATE);
        ArmState_Run(&armState);
        Task_CycleEnd(SYSTEM_TASK_STATE);
        Task_Beat(SYSTEM_TASK_STATE);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_STATE_PERIOD_MS));
    }
}

void ArmTask(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        Task_CycleBegin(SYSTEM_TASK_ARM);
        ArmState_Apply(&armState, &armInstance);
        Arm_Run(&armInstance);
        if (armDualBoard)
            B2B_ArmPublish(&armState.adapter, &armInstance, &b2bInstance, BSP_Timer_GetTickMs());
        Task_CycleEnd(SYSTEM_TASK_ARM);
        Task_Beat(SYSTEM_TASK_ARM);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_ARM_PERIOD_MS));
    }
}
