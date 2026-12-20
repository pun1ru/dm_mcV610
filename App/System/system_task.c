#include "system_task.h"
#include "robot_adapter.h"

#include "FreeRTOS.h"
#include "WS2812.h"
#include "system_comm.h"
#include "system_monitor.h"
#include "system_define.h"
#include "system_instance.h"
#include "task.h"

#define TASK_MONITOR_EVALUATE_DIVIDER   (TASK_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_CAN_MONITOR_DIVIDER        (TASK_CAN_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_MONITOR_BREATHE_PERIOD_MS  2000U
#define TASK_MONITOR_BREATHE_GREEN      255U

void MonitorTask(void *argument)
{
    TickType_t last_wake;
    TickType_t loop_period = pdMS_TO_TICKS(TASK_MONITOR_LOOP_PERIOD_MS);
    uint8_t evaluate_divider = 0U;
    uint8_t can_monitor_divider = 0U;

    (void)argument;
    last_wake = xTaskGetTickCount();
    WS2812_Breathe_Start(0U, TASK_MONITOR_BREATHE_GREEN, 0U,
                         TASK_MONITOR_BREATHE_PERIOD_MS);

    for (;;)
    {
        Monitor_Collect(&systemMonitor);
        //can检查，恢复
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
            SystemMonitor_Poll();
        }

        vTaskDelayUntil(&last_wake, loop_period);
        if ((TickType_t)(xTaskGetTickCount() - last_wake) >= loop_period)
        {
            last_wake = xTaskGetTickCount();
        }
    }
}

// RobotTask 发布底盘指令，底盘任务独占 Krab 实例；遥控掉线或请求过期时保护。
static TickType_t krab_request_tick;
static KrabInput_t krab_request;

void RobotTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Monitor_CycleBegin(robot_heartbeat);
        Robot_Run(&robotInstance);
        const KrabInput_t request = RobotAdapter_ChassisInput(&robotInstance);
        taskENTER_CRITICAL();
        krab_request = request;
        krab_request_tick = xTaskGetTickCount();
        taskEXIT_CRITICAL();
        Monitor_CycleEnd(robot_heartbeat);
        Monitor_Heartbeat(robot_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_ROBOT_PERIOD_MS));
    }
}

/* Hero 的 IMU -> Estimate -> Control 链由 2 ms 节拍驱动，这里独立定周期。 */
void KrabChassisTask(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(TASK_KRAB_PERIOD_MS);
    for (;;)
    {
        Monitor_CycleBegin(krab_heartbeat);
        taskENTER_CRITICAL();
        KrabInput_t input = krab_request;
        const TickType_t age = xTaskGetTickCount() - krab_request_tick;
        taskEXIT_CRITICAL();
        if (age > pdMS_TO_TICKS(5U * TASK_ROBOT_PERIOD_MS))
            input = (KrabInput_t){.state = KRAB_PROTECTED};
        Krab_Input(&krabInstance, &input);
        Krab_Run(&krabInstance);
        Monitor_CycleEnd(krab_heartbeat);
        Monitor_Heartbeat(krab_heartbeat);
        vTaskDelayUntil(&last_wake, period);
        if ((TickType_t)(xTaskGetTickCount() - last_wake) >= period)
            last_wake = xTaskGetTickCount();
    }
}

void CanTransmitTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        Comm_ProcessCanTransmit();
        Monitor_Heartbeat(can_tx_heartbeat);
    }
}

void UartTransmitTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        UART_MonitorPoll();
        Comm_ProcessUartTransmit();
        Monitor_Heartbeat(uart_tx_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_UART_TRANSMIT_PERIOD_MS));
    }
}
