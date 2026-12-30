#include "system_task.h"

#include "FreeRTOS.h"
#include "WS2812.h"
#include "bsp_buzzer.h"
#include "bsp_timer.h"
#include "comm_init.h"
#include "system_define.h"
#include "system_instance.h"
#include "task.h"

#define TASK_MONITOR_EVALUATE_DIVIDER   (TASK_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_CAN_MONITOR_DIVIDER        (TASK_CAN_MONITOR_PERIOD_MS / TASK_MONITOR_LOOP_PERIOD_MS)
#define TASK_MONITOR_ALERT_PITCH        69U
#define TASK_MONITOR_BREATHE_PERIOD_MS  2000U
#define TASK_MONITOR_BREATHE_GREEN      255U

/* 每个任务循环末尾发一次心跳 */

/*--------------------------------------基础任务--------------------------------------*/
void MonitorTask(void *argument)
{
    TickType_t last_wake;
    TickType_t loop_period = pdMS_TO_TICKS(TASK_MONITOR_LOOP_PERIOD_MS);
    uint8_t evaluate_divider = 0U;
    uint8_t can_monitor_divider = 0U;
    uint8_t buzzer_active = 0U;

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
            if (buzzer_active != 0U)
            {
                Buzzer_PlayPitch(0U);
                buzzer_active = 0U;
            }
            if (Monitor_Evaluate(&systemMonitor) != 0U)
            {
                Buzzer_PlayPitch(TASK_MONITOR_ALERT_PITCH);
                buzzer_active = 1U;
            }
        }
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
        Monitor_Heartbeat(can_tx_heartbeat);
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
        Monitor_CycleBegin(uart_tx_heartbeat);
        UART_MonitorPoll();
        Comm_ProcessUartTransmit();
        Monitor_CycleEnd(uart_tx_heartbeat);
        Monitor_Heartbeat(uart_tx_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_UART_TRANSMIT_PERIOD_MS));
    }
}

/*--------------------------------------模块任务--------------------------------------*/
/* 遥控状态机：
 * 双上拨（左右拨杆都在上挡）-> 保护，七个关节全部发零指令；
 * 左中 + 右下 -> TEST，CH1 增量调整选中关节，CH4 循环切换 J0~J6；
 * 左中 + 右中 -> ARM_IK，CH1~CH3 调位置，CH4 切换后 CH0/CH2/CH3 调姿态；
 * 左上 + 右下 -> 本机 ARM_MASTER，主臂 ARM_SERVANT，跟随七轴角度；
 * 左下 + 右下 -> TRAJ，关节轨迹调试：拨动 CH4 过阈值触发，从当前角规划到固定测试角；
 * 左下 + 右中 -> TRAJ_CART，笛卡尔轨迹调试：拨动 CH4 过阈值触发，末端从进入时的位姿规划到固定测试角的正解位姿；
 * 左上 + 右中 -> 本机 ARM_MASTER，主臂 ARM_ENABLE，不跟随控制器角度；
 * 离开上述两个遥操档或遥控掉线时，向主臂发送保护。 */
static RemoteControllerState_t Arm_RcStateSync(Arm_t *arm)
{
    DT7RecData raw;
    DT7CmdData command;
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * (TickType_t)portTICK_PERIOD_MS);
    uint8_t rc_online = RC_Remote_IsOnline(&rc_receiver, now_ms, RC_DBUS_ONLINE_TIMEOUT_MS);

    Arm_SetRcOnline(arm, rc_online != 0U);

    /* 没有有效帧、掉线，或者两个拨杆都在上挡，都按保护处理 */
    if (rc_online == 0U || RC_Remote_Read(&rc_receiver, &raw, &command) == 0U ||
        (command.switch_left == DT7_RC_SW_UP && command.switch_right == DT7_RC_SW_UP))
    {
        Arm_SetRcInput(arm, 0, 0, 0, 0, 0);
        (void)Arm_SetState(arm, ARM_PROTECTED);
        return REMOTE_CONTROLLER_PROTECTED;
    }

    Arm_SetRcInput(arm, command.ch0, command.ch1, command.ch2,
                   command.ch3, command.ch4);

    if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_DOWN)
    {
        (void)Arm_SetState(arm, ARM_POS_TEST);
        return REMOTE_CONTROLLER_PROTECTED;
    }
    else if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_MID)
    {
        (void)Arm_SetState(arm, ARM_IK);
        return REMOTE_CONTROLLER_PROTECTED;
    }
    else if (command.switch_left == DT7_RC_SW_UP &&
             (command.switch_right == DT7_RC_SW_MID || command.switch_right == DT7_RC_SW_DOWN))
    {
        if (!Arm_SetState(arm, ARM_MASTER)) return REMOTE_CONTROLLER_PROTECTED;
        return command.switch_right == DT7_RC_SW_MID ? REMOTE_CONTROLLER_FREE
                                                     : REMOTE_CONTROLLER_SERVANT;
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_DOWN)
    {
        (void)Arm_SetState(arm, ARM_TRAJ);
        return REMOTE_CONTROLLER_PROTECTED;
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_MID)
    {
        (void)Arm_SetState(arm, ARM_TRAJ_CART);
        return REMOTE_CONTROLLER_PROTECTED;
    }
    else
    {
        (void)Arm_SetState(arm, command.switch_right == DT7_RC_SW_MID ? ARM_ENABLE : ARM_PROTECTED);
        return REMOTE_CONTROLLER_PROTECTED;
    }
}

/* 模块任务往这里加：循环里调用模块运行函数，末尾 Monitor_Heartbeat，再 vTaskDelayUntil */
void ArmTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Monitor_CycleBegin(arm_heartbeat);
        const RemoteControllerState_t remote_requested = Arm_RcStateSync(&armInstance);
        Arm_Run(&armInstance);
        RemoteController_Run(&remoteController, &armInstance,
                             BSP_Timer_GetTickMs(), remote_requested);
        Monitor_CycleEnd(arm_heartbeat);
        Monitor_Heartbeat(arm_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_ARM_PERIOD_MS));
    }
}
