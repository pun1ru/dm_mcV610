#include "system_task.h"

#include "FreeRTOS.h"
#include "WS2812.h"
#include "bsp_buzzer.h"
#include "bsp_timer.h"
#include "comm_init.h"
#include "music_mardio.h"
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
    uint8_t alert_last = 0U;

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
            /* 只在告警状态变化时通知音乐任务，监控任务不再直接操作蜂鸣器 */
            uint8_t alert_now = (Monitor_Evaluate(&systemMonitor) != 0U) ? 1U : 0U;
            if (alert_now != alert_last)
            {
                alert_last = alert_now;
                buzzer_alert_on = alert_now;
                (void)xSemaphoreGive(buzzer_alert_sem);
            }
        }
        vTaskDelayUntil(&last_wake, loop_period);
        if ((TickType_t)(xTaskGetTickCount() - last_wake) >= loop_period)
        {
            last_wake = xTaskGetTickCount();
        }
    }
}

void MusicTask(void *argument)
{
    (void)argument;

    //play_song(&SilhouetteDance_song);

    for (;;)
    {
        if (xSemaphoreTake(buzzer_alert_sem, portMAX_DELAY) == pdTRUE)
        {
            Buzzer_PlayPitch(buzzer_alert_on != 0U ? TASK_MONITOR_ALERT_PITCH : 0U);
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
 * 左中 + 右上 -> ARM_SPD_TEST，速度测试：CH1 正负超过阈值时被测关节正反转匀速（速度环），CH4 循环切换被测关节，其余关节角度环保持；
 * 左上 + 右下 -> HOST，由上位机设定关节目标；
 * 左下 + 右下 -> TRAJ，关节轨迹调试：拨动 CH4 过阈值触发，从当前角规划到固定测试角；
 * 左下 + 右中 -> TRAJ_CART，笛卡尔轨迹调试：拨动 CH4 过阈值触发，末端从进入时的位姿规划到固定测试角的正解位姿；
 * 左下 + 右上 -> ARM_FORCE_TEST，力矩测试：关节开环，CH1 / CH2 / CH3 分别输出 TCP 系 X / Y / Z 轴力矩（默认 0.5 N*m），CH4 边沿触发夹爪抓取 / 松开；
 * 右拨杆中挡 -> 使能，关节角度环工作，目标默认对齐当前关节角，PID 参数全 0 时不出力；
 * 其余拨杆组合、遥控掉线或没有有效帧 -> 保护。
 *
 * auto 调试锁存：双上拨保护下，CH4 正向超过阈值一次（需先回中才能触发）-> 进入 auto 调试，双上拨仍然是保护；
 * 锁存期间拨杆含义改为：左中 + 右上 -> AUTO1，左下 + 右中 -> AUTO2，左下 + 右下 -> AUTO3，其余组合 -> ENABLE。
 * 退出：双上拨保护下 CH4 反向超过阈值一次，或遥控掉线 / 没有有效帧。 */
static void Arm_RcStateSync(Arm_t *arm)
{
    DT7RecData raw;
    DT7CmdData command;
    static uint8_t auto_debug = 0U;     /* auto 调试锁存 */
    static uint8_t ch4_armed = 0U;      /* 保护态下 CH4 回中后才允许下一次触发 */
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * (TickType_t)portTICK_PERIOD_MS);
    uint8_t rc_online = RC_Remote_IsOnline(&rc_receiver, now_ms, RC_DBUS_ONLINE_TIMEOUT_MS);

    Arm_SetRcOnline(arm, rc_online != 0U);

    /* 没有有效帧、掉线：保护，并清掉 auto 调试锁存 */
    if (rc_online == 0U || RC_Remote_Read(&rc_receiver, &raw, &command) == 0U)
    {
        auto_debug = 0U;
        ch4_armed = 0U;
        Arm_SetRcInput(arm, 0, 0, 0, 0, 0);
        (void)Arm_SetState(arm, ARM_PROTECTED);
        return;
    }

    /* 双上拨：保护。CH4 边沿在这里切换 auto 调试锁存 */
    if (command.switch_left == DT7_RC_SW_UP && command.switch_right == DT7_RC_SW_UP)
    {
        if (command.ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
        {
            if (ch4_armed != 0U)
            {
                auto_debug = 1U;
                ch4_armed = 0U;
            }
        }
        else if (command.ch4 < -ARM_TEST_CH4_SWITCH_THRESHOLD)
        {
            if (ch4_armed != 0U)
            {
                auto_debug = 0U;
                ch4_armed = 0U;
            }
        }
        else if (command.ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD && command.ch4 > -ARM_TEST_CH4_RELEASE_THRESHOLD)
        {
            ch4_armed = 1U;
        }
        Arm_SetRcInput(arm, 0, 0, 0, 0, 0);
        (void)Arm_SetState(arm, ARM_PROTECTED);
        return;
    }
    ch4_armed = 0U;     /* 离开双上拨后，回到保护要先让 CH4 回中 */

    Arm_SetRcInput(arm, command.ch0, command.ch1, command.ch2,
                   command.ch3, command.ch4);

    if (auto_debug != 0U)
    {
        if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_UP)
        {
            (void)Arm_SetState(arm, ARM_AUTO1);
        }
        else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_MID)
        {
            (void)Arm_SetState(arm, ARM_AUTO2);
        }
        else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_DOWN)
        {
            (void)Arm_SetState(arm, ARM_AUTO3);
        }
        else
        {
            (void)Arm_SetState(arm, ARM_ENABLE);
        }
        return;
    }

    if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_DOWN)
    {
        (void)Arm_SetState(arm, ARM_POS_TEST);
    }
    else if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_MID)
    {
        (void)Arm_SetState(arm, ARM_IK);
    }
    else if (command.switch_left == DT7_RC_SW_UP && command.switch_right == DT7_RC_SW_DOWN)
    {
        (void)Arm_SetState(arm, ARM_HOST);
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_DOWN)
    {
        (void)Arm_SetState(arm, ARM_TRAJ);
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_MID)
    {
        (void)Arm_SetState(arm, ARM_TRAJ_CART);
    }
    else if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_UP)
    {
        (void)Arm_SetState(arm, ARM_SPD_TEST);
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_UP)
    {
        (void)Arm_SetState(arm, ARM_FORCE_TEST);
    }
    else
    {
        (void)Arm_SetState(arm, command.switch_right == DT7_RC_SW_MID ? ARM_ENABLE : ARM_PROTECTED);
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
        Arm_RcStateSync(&armInstance);
        Arm_Run(&armInstance);
        Monitor_CycleEnd(arm_heartbeat);
        Monitor_Heartbeat(arm_heartbeat);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_ARM_PERIOD_MS));
    }
}
