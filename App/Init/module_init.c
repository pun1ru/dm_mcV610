#include "system_init.h"
#include "system_monitor.h"
#include "system_define.h"
#include "system_instance.h"

/* 整机接线模式：单板由本地 DT7 控制；双板仅由 CAN3 底盘控制，断链保护。 */
#define ARM_BOARD_SINGLE  1U
#define ARM_BOARD_DUAL    2U
#define ARM_BOARD_MODE    ARM_BOARD_DUAL

#if ARM_BOARD_MODE != ARM_BOARD_SINGLE && ARM_BOARD_MODE != ARM_BOARD_DUAL
#error "Invalid ARM_BOARD_MODE"
#endif
const bool armDualBoard = (ARM_BOARD_MODE == ARM_BOARD_DUAL);

//每个模块的配置按外设、通信、电机、状态、参数五层写,没有就不写
/*--------------------------------------监控--------------------------------------*/
//宏参数不能叫 period_ms，会和成员名 .period_ms 一起被替换
#define MONITOR_TASK_ENTRY(id, task_name, handle, period, timeout)       \
    [id] =                                                      \
    {                                                           \
        .name = (task_name),                                    \
        .task_handle = &(handle),                               \
        .period_ms = (period),                                  \
        .timeout_ms = (timeout),                                \
        .on_event = SystemMonitor_OnTaskEvent,                  \
        .context = NULL,                                        \
        .heartbeat = &systemTaskHeartbeat[id],                  \
    }

/* 必须是 static：Monitor 只保存这个表的指针，不拷贝内容 */
static const MonitorTaskConfig_t monitorTasks[SYSTEM_TASK_COUNT] =
{
    MONITOR_TASK_ENTRY(SYSTEM_TASK_CAN_TRANSMIT, "can_tx", CanTransmitTaskHandle, TASK_CAN_TRANSMIT_PERIOD_MS, MONITOR_CAN_TX_TIMEOUT_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_UART_TRANSMIT, "uart_tx", UartTransmitTaskHandle, TASK_UART_TRANSMIT_PERIOD_MS, MONITOR_UART_TX_TIMEOUT_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_ARM, "arm", ArmTaskHandle, TASK_ARM_PERIOD_MS, MONITOR_ARM_TIMEOUT_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_STATE, "state", StateTaskHandle, TASK_STATE_PERIOD_MS, MONITOR_STATE_TIMEOUT_MS),
};

static void Module_MonitorInit(void)
{
    const MonitorConfig_t config =
    {
        .comm = {.monitor_task = &MonitorTaskHandle},
        .param =
        {
            .sample_period_ms = TASK_MONITOR_LOOP_PERIOD_MS,
            .task_count = SYSTEM_TASK_COUNT,
            .tasks = monitorTasks,
        },
    };
    const BaseType_t ok = Monitor_Init(&systemMonitor, &config);
    configASSERT(ok == pdPASS);
}

/*--------------------------------------七轴臂（实机参数待定）--------------------------------------*/
#define ARM_JOINT_NUM                 7U
#define ARM_ROLE                      ARM_ROLE_SERVANT
#define ARM_CYCLE_S                   (TASK_ARM_PERIOD_MS * 0.001f)

/* 暂不提供机构尺寸、零点、方向、限位和 PID；确认机械结构后逐项填写。 */
#define BIG7AXIS_PARAM_TBD            0.0f
#define BIG7AXIS_ZERO_TBD             0U
#define BIG7AXIS_DIRECTION_TBD        1
#define BIG7AXIS_END_TO_TCP           {{1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}}
#define BIG7AXIS_GAIN_TBD             {0}
#define BIG7AXIS_LIMIT_TBD            {0}
#define BIG7AXIS_ZERO_POINTS          {BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD, BIG7AXIS_ZERO_TBD}
#define BIG7AXIS_DIRECTIONS           {BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD, BIG7AXIS_DIRECTION_TBD}
#define BIG7AXIS_LIMITS               {BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD, BIG7AXIS_LIMIT_TBD}
#define BIG7AXIS_GAINS                {BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD, BIG7AXIS_GAIN_TBD}
#define BIG7AXIS_SPEED_GAINS          BIG7AXIS_GAINS
#define BIG7AXIS_TRAJ_TARGETS         {BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD}
static void Module_ArmInit(void)
{
    CanInstance_t *can1 = &can_instances[SYSTEM_CAN1_INDEX];
    CanInstance_t *can2 = &can_instances[SYSTEM_CAN2_INDEX];
    const ArmConfig_t config =
    {
        .periph = {.can = {[ARM_J0] = can2, [ARM_J1] = can2,
                           [ARM_J2] = can1, [ARM_J3] = can1, [ARM_J4] = can1,
                           [ARM_J5] = can1, [ARM_J6] = can1}},
        .motor = {.joint = {[ARM_J0] = &armJ0Motor.base, [ARM_J1] = &armJ1Motor.base,
                            [ARM_J2] = &armJ2Motor.base, [ARM_J3] = &armJ3Motor.base,
                            [ARM_J4] = &armJ4Motor.base, [ARM_J5] = &armJ5Motor.base,
                            [ARM_J6] = &armJ6Motor.base},
                  .yaw_motor = &armYawMotor.base,
                  .waist_motor = &armWaistMotor.base,
                  .tcp_motor = &armGripperMotor.base},
        .state = {.role = ARM_ROLE, .init_state = ARM_PROTECTED},
        /* 标定入口：从 armWaistMotor.base.feedback.multi_angle_rad 读取所需角度。
         * 填入 target_rad、实测限位、正的限速后才允许使能。全零配置仅查询反馈。
         * 这些值均为电机原生 rad、rad/s，不使用七轴的角度制和零点表。 */
        .waist = {.target_rad = 0.0f, .min_rad = 0.0f, .max_rad = 0.0f, .speed_rad_s = 0.0f},
        /* Yaw 还需填写 MIT 增益并打开 ARM_YAW_ENABLE_ALLOWED。
         * 退出保护后从当前位置向目标缓动，运行中可用 Arm_SetYawTargetRad 更新目标。 */
        .yaw = {.target_rad = 0.0f, .min_rad = 0.0f, .max_rad = 0.0f, .speed_rad_s = 0.0f,
                  .kp = 0.0f, .kd = 0.0f},
        .param =
        {
            .joint_count = ARM_JOINT_NUM,
            .use_differential = false,
            /* J0 固定竖直，以下七行以 J0 局部系为参考，未乘入 J0 到 B 的固定变换。
             * 改进 DH 字段顺序为 alpha_deg、a_m、d_m、theta_offset_deg。 */
            .dh = {
                [ARM_J0] = {  0.0f, -0.3105f, 0.140830475f,   0.0f}, /* J1 */
                [ARM_J1] = {-90.0f,  0.0f,    0.0044f,        0.0f}, /* J2 */
                [ARM_J2] = { 90.0f,  0.0f,    0.1990f,        0.0f}, /* J3 */
                [ARM_J3] = {-90.0f,  0.0f,    0.0025f,      -90.0f}, /* J4 */
                [ARM_J4] = { 90.0f,  0.0f,    0.1910f,        0.0f}, /* J5 */
                [ARM_J5] = {-90.0f,  0.0f,    0.0003f,        0.0f}, /* J6 */
                [ARM_J6] = { 90.0f,  0.0f,    0.0344f,        0.0f}, /* J7 */
            },
            .end_to_tcp = BIG7AXIS_END_TO_TCP,
            .zero_point = BIG7AXIS_ZERO_POINTS,
            .direction = BIG7AXIS_DIRECTIONS,
            .limit = BIG7AXIS_LIMITS,
            .gain = BIG7AXIS_GAINS,
            .speed_gain = BIG7AXIS_SPEED_GAINS,
            .speed_target_dps = {BIG7AXIS_PARAM_TBD},
            .traj = {.duration_s = 1.0f, .cycle_s = ARM_CYCLE_S,
                     .end_abs_deg = BIG7AXIS_TRAJ_TARGETS},
        },
    };
    const bool armReady = Arm_Init(&armInstance, &config);
    configASSERT(armReady);
    /* 两个辅助轴目前都在 CAN2。以后迁移 Yaw 时，收发总线须一起改。 */
    const bool yawBound = Motor_BindCan(&armYawMotor.base, can2);
    const bool waistBound = Motor_BindCan(&armWaistMotor.base, can2);
    configASSERT(yawBound && waistBound);
}
/*--------------------------------------上位机--------------------------------------*/
//收发共用 UART10（921600）：发送任务周期调 Host_Transmit，接收中断只校验并入队，
//命令执行和应答都在任务上下文完成；Host 直接访问 armInstance 的上位机目标接口
static void Module_HostInit(void)
{
    const HostConfig_t config =
    {
        .periph = {.uart = &uart_instances[SYSTEM_UART10_INDEX]},
        .param = {.state_divider = HOST_STATE_DIVIDER},
    };

    Host_InitArm(&hostInstance, &config, &armInstance);
    (void)Host_BindUart(&hostInstance);
}

/*--------------------------------------入口--------------------------------------*/
static void Module_B2BInit(void)
{
    const B2BConfig_t config = {
        .can = &can_instances[SYSTEM_CAN3_INDEX],
        .role = B2B_ROLE_ARM,
        .param = B2B_ParamDefault(),
    };
    const bool bound = B2B_Init(&b2bInstance, &config);
    configASSERT(bound);
}

void Module_Init(void)
{
    Module_MonitorInit();
    Module_ArmInit();
    if (armDualBoard) Module_B2BInit();
    Module_HostInit();
    const ArmStateConfig_t state = {
        .remote = &rc_receiver,
        .link = armDualBoard ? &b2bInstance : NULL,
        .queue = armCmdQueue,
        .cmd_timeout_ms = ARM_CMD_TIMEOUT_MS,
        .pair_window_ms = ARM_B2B_PAIR_WINDOW_MS,
        .target_timeout_ms = ARM_B2B_TARGET_TIMEOUT_MS,
    };
    ArmState_Init(&armState, &state);
}
