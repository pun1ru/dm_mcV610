#include "system_task.h"

#include "FreeRTOS.h"
#include "bsp_timer.h"
#include <math.h>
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

// RobotTask 把 Robot_Run 产出的指令投递到队列，底盘任务独占 Krab 实例；指令过期时保护。
void RobotTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Monitor_CycleBegin(robot_heartbeat);
        B2B_Update(&b2bInstance, BSP_Timer_GetTickMs());
        Robot_Run(&robotInstance);
        Robot_Publish(&robotInstance);
        B2B_Transmit(&b2bInstance, BSP_Timer_GetTickMs());
        Monitor_CycleEnd(robot_heartbeat);
        Monitor_Heartbeat(robot_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_ROBOT_PERIOD_MS));
    }
}

void KrabChassisTask(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(TASK_KRAB_PERIOD_MS);
    for (;;)
    {
        Monitor_CycleBegin(krab_heartbeat);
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

void INS_Task(void *argument)
{
    (void)argument;
    /* BMI088 复位含忙等；连接期间让 Robot 和底盘控制优先运行。 */
    vTaskPrioritySet(NULL, tskIDLE_PRIORITY + 1U);
    while (!INS_Connect(&board_ins)) {
        vTaskDelay(pdMS_TO_TICKS(100U));
    }
    vTaskPrioritySet(NULL, TASK_INS_PRIORITY);
    const TickType_t period = pdMS_TO_TICKS(TASK_INS_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_cycle = BSP_Timer_GetCycle();
    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        if ((TickType_t)(xTaskGetTickCount() - last_wake) >= period)
            last_wake = xTaskGetTickCount();

        Monitor_CycleBegin(ins_heartbeat);
        const uint32_t previous = board_ins.update_count;
        INS_Run(&board_ins, BSP_Timer_GetDeltaT(&last_cycle));
        const MadgwickAHRS_t *a = &board_ins.attitude;
        if (previous != board_ins.update_count && isfinite(a->Roll) &&
            isfinite(a->Pitch) && isfinite(a->Yaw)) {
            const B2BImu_t imu = {
                .roll_cdeg = B2B_DegToCdeg(a->Roll),
                .pitch_cdeg = B2B_DegToCdeg(a->Pitch),
                .yaw_cdeg = B2B_DegToCdeg(a->Yaw),
                .seq = (uint16_t)board_ins.update_count,
            };
            B2B_SendImu(&b2bInstance, &imu);
        }
        Monitor_CycleEnd(ins_heartbeat);
        Monitor_Heartbeat(ins_heartbeat);
    }
}
