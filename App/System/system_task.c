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

#if CAN3_TEST_ENABLE
/* CAN3: standard CAN FD frame with BRS. Keep classic-only nodes off this bus. */
static void Task_Can3Test(void)
{
    static uint8_t seq;
    const uint8_t data[16] = {0xCA, 0xFD, 0x03, seq++, 0x04, 0x05, 0x06, 0x07,
                              0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};
    (void)CANTransmit_EnqueueFD(can_instances[SYSTEM_CAN3_INDEX].can,
                                CAN3_TEST_ID, data, sizeof(data), 1U);
}
#endif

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
#if CAN3_TEST_ENABLE
        static uint32_t test_elapsed_ms;
        test_elapsed_ms += TASK_MONITOR_LOOP_PERIOD_MS;
        if (test_elapsed_ms >= CAN3_TEST_PERIOD_MS)
        {
            test_elapsed_ms = 0U;
            Task_Can3Test();
        }
#endif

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
        Comm_ProcessUartTransmit();
        Task_CycleEnd(SYSTEM_TASK_UART_TRANSMIT);
        Task_Beat(SYSTEM_TASK_UART_TRANSMIT);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_UART_TRANSMIT_PERIOD_MS));
    }
}

/*--------------------------------------模块任务--------------------------------------*/
void INS_Task(void *argument)
{
    TickType_t last_wake;
    uint32_t last_cycle;

    (void)argument;
    last_wake = xTaskGetTickCount();
    last_cycle = BSP_Timer_GetCycle();

    for (;;)
    {
        if (board_ins.ready == 0U && INS_Connect(&board_ins) != 0U)
        {
            last_wake = xTaskGetTickCount();
            last_cycle = BSP_Timer_GetCycle();
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_INS_PERIOD_MS));
        Task_CycleBegin(SYSTEM_TASK_INS);
        INS_Run(&board_ins, BSP_Timer_GetDeltaT(&last_cycle));
        Task_CycleEnd(SYSTEM_TASK_INS);
        Task_Beat(SYSTEM_TASK_INS);
    }
}

void GimbalTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    /* 等 INS 完成初始化、电机上电回传反馈后再进入控制循环 */
    vTaskDelay(pdMS_TO_TICKS(TASK_GIMBAL_STARTUP_DELAY_MS));
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Task_CycleBegin(SYSTEM_TASK_GIMBAL);
        Gimbal_Run(&gimbalInstance);
        Task_CycleEnd(SYSTEM_TASK_GIMBAL);
        Task_Beat(SYSTEM_TASK_GIMBAL);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_GIMBAL_PERIOD_MS));
    }
}

/* 摩擦轮反馈有效且转速到位才允许拨弹，不依赖裁判系统 */
static bool Task_StirWheelsReady(void)
{
    if (!shooterInstance.observer.valid) return false;
    const float rpm = shooterInstance.config.param.fric_rpm;
    for (uint8_t i = 0; i < shooterInstance.config.motor.wheel_count; ++i)
    {
        const float actual = shooterInstance.observer.speed_rpm[i];
        if (!(actual >= rpm * 0.95f && actual <= rpm * 1.05f)) return false;
    }
    return true;
}

/* 只在成功解析新帧时刷新有效期，拒绝旧热量或未更新的机器人状态。 */
static bool Task_StirAllowed(void)
{
#if STIR_NO_REFEREE_DEBUG
    /* 无裁判系统调试：跳过机器人状态、热量与帧超时限制 */
    return Task_StirWheelsReady();
#else
    static uint32_t status_seq, heat_seq;
    static TickType_t status_tick, heat_tick;
    const TickType_t now = xTaskGetTickCount();
    taskENTER_CRITICAL();
    if (status_seq != referee_status_seq)
    {
        status_seq = referee_status_seq;
        status_tick = now;
    }
    if (heat_seq != referee_heat_seq)
    {
        heat_seq = referee_heat_seq;
        heat_tick = now;
    }
    const bool heat_ok = ext_game_robot_status.power_management_shooter_output &&
        ext_game_robot_status.shooter_barrel_heat_limit >= ext_power_heat_data.shooter_42mm_barrel_heat + 100U;
    taskEXIT_CRITICAL();
    if (!status_seq || !heat_seq || !heat_ok || now - status_tick > pdMS_TO_TICKS(500U) ||
        now - heat_tick > pdMS_TO_TICKS(100U)) return false;
    return Task_StirWheelsReady();
#endif
}

static void Task_Stir(void)
{
    const bool active = stirInstance.output_enable && shooterInstance.state == SHOOTER_ENABLED &&
                        shooterInstance.observer.valid && stirInstance.bound;
    const StirInput_t input = {
        .state = active ? STIR_MOVING : STIR_PROTECTED,
        .fire_request = shooterInstance.stir_request,
        .fire_allowed = Task_StirAllowed(),
    };
    Stir_Input(&stirInstance, &input);
    Stir_Estimate(&stirInstance);
    Stir_Control(&stirInstance);
    /* 控制计算 500 Hz，位置速度命令 100 Hz。
     * 保护态仍按 hero_down 拨盘帧的语义发送 position=0、velocity=0，
     * 让驱动器继续回传状态；使能、失能、清错只在输出状态边沿发送一次。 */
    static uint32_t elapsed_ms = 10U;
    static bool driving;
    Motor_t *motor = &stirMotor.base;
    if (!stirInstance.bound || motor->motorops.sendcommand == NULL) return;

    elapsed_ms += TASK_SHOOTER_PERIOD_MS;
    if (stirInstance.command_valid)
    {
        if (!driving)
        {
            if (motor->motorops.enable != NULL)
            {
                motor->motorops.enable(motor);
            }
            driving = true;
        }
        else if (elapsed_ms < 10U)
        {
            return;
        }
        motor->motorops.sendcommand(motor);
        elapsed_ms = 0U;
    }
    else
    {
        if (driving)
        {
            if (motor->motorops.disable != NULL)
            {
                motor->motorops.disable(motor);
            }
            if (motor->motorops.clearerror != NULL)
            {
                motor->motorops.clearerror(motor);
            }
            driving = false;
            elapsed_ms = 0U;
        }
        if (elapsed_ms < 10U)
        {
            return;
        }

        /* MODE_POSITION 下发 0x108：8 字节依次为 float position、float velocity。 */
        motor->motorcmd.position = 0.0f;
        motor->motorcmd.velocity = 0.0f;
        motor->motorops.sendcommand(motor);
        elapsed_ms = 0U;
    }
}

/* 摩擦轮在没收到反馈前按失联清零输出，不用像云台那样等启动延时 */
void ShooterTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Task_CycleBegin(SYSTEM_TASK_SHOOTER);
        Shooter_Run(&shooterInstance);
        Task_Stir();
        Task_CycleEnd(SYSTEM_TASK_SHOOTER);
        Task_Beat(SYSTEM_TASK_SHOOTER);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_SHOOTER_PERIOD_MS));
    }
}

void StateTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        Task_CycleBegin(SYSTEM_TASK_STATE);
        GimbalAmmoState_Run(&gimbalAmmoState);
        Task_CycleEnd(SYSTEM_TASK_STATE);
        Task_Beat(SYSTEM_TASK_STATE);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_STATE_PERIOD_MS));
    }
}
