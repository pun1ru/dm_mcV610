#include "system_init.h"

#include "gimbal.h"
#include "tim.h"
#include "system_monitor.h"
#include "system_define.h"
#include "system_instance.h"

//每个模块的配置按外设、通信、电机、状态、参数五层写,没有就不写
/*--------------------------------------监控--------------------------------------*/
//超过这个时间没有心跳就判失联，取一个评估窗口的长度
#define MONITOR_TASK_TIMEOUT_MS       TASK_MONITOR_PERIOD_MS

//宏参数不能叫 period_ms，会和成员名 .period_ms 一起被替换
#define MONITOR_TASK_ENTRY(id, task_name, handle, period)       \
    [id] =                                                      \
    {                                                           \
        .name = (task_name),                                    \
        .task_handle = &(handle),                               \
        .period_ms = (period),                                  \
        .timeout_ms = MONITOR_TASK_TIMEOUT_MS,                  \
        .on_event = SystemMonitor_OnTaskEvent,                  \
        .context = NULL,                                        \
        .heartbeat = &systemTaskHeartbeat[id],                  \
    }

/* 必须是 static：Monitor 只保存这个表的指针，不拷贝内容 */
static const MonitorTaskConfig_t monitorTasks[SYSTEM_TASK_COUNT] =
{
    MONITOR_TASK_ENTRY(SYSTEM_TASK_CAN_TRANSMIT, "can_tx", CanTransmitTaskHandle, TASK_CAN_TRANSMIT_PERIOD_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_UART_TRANSMIT, "uart_tx", UartTransmitTaskHandle, TASK_UART_TRANSMIT_PERIOD_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_INS, "ins", INSTaskHandle, TASK_INS_PERIOD_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_GIMBAL, "gimbal", GimbalTaskHandle, TASK_GIMBAL_PERIOD_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_STATE, "state", StateTaskHandle, TASK_STATE_PERIOD_MS),
    MONITOR_TASK_ENTRY(SYSTEM_TASK_SHOOTER, "shooter", ShooterTaskHandle, TASK_SHOOTER_PERIOD_MS),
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
    (void)Monitor_Init(&systemMonitor, &config);
}

/*--------------------------------------INS--------------------------------------*/
#define INS_MADGWICK_BETA 0.05f

/* IMU 温控：PID 参数沿用旧 imu_temp_ctrl，目标 50℃，70℃ 超温硬关断（回落到 65℃ 恢复），
 * 传感器量程按 BMI088 的 -40~125℃ 判断有效；输出脉冲上限沿用旧的 500 */
#define IMU_TEMP_CTRL_ENABLE          1U        //开了不要随便打断点!!!!
#define IMU_TEMP_TARGET_C             50.0f
#define IMU_TEMP_CUTOFF_C             70.0f
#define IMU_TEMP_CUTOFF_HYST_C        5.0f
#define IMU_TEMP_SENSOR_MIN_C         (-40.0f)
#define IMU_TEMP_SENSOR_MAX_C         125.0f
#define IMU_TEMP_PID_KP               100.0f
#define IMU_TEMP_PID_KI               50.0f
#define IMU_TEMP_PID_KD               10.0f
#define IMU_TEMP_PID_OUTPUT_MAX       500.0f
#define IMU_TEMP_PID_SUM_MAX          (IMU_TEMP_PID_OUTPUT_MAX / IMU_TEMP_PID_KI)

static void Module_InsInit(void)
{
    const INSConfig_t config =
    {
        .comm = {.msg_queue = insMsgQueue},
        .param =
        {
            .beta = INS_MADGWICK_BETA,
            .mount =
            {
                { 0.0f, -1.0f,  0.0f},
                {-1.0f,  0.0f,  0.0f},
                { 0.0f,  0.0f, -1.0f},
            },
        },
        .temp =
        {
            .periph =
            {
                .timer = &htim3,
                .channel = TIM_CHANNEL_4,
            },
            .param =
            {
                .target_temp_c = IMU_TEMP_TARGET_C,
                .cutoff_temp_c = IMU_TEMP_CUTOFF_C,
                .cutoff_hysteresis_c = IMU_TEMP_CUTOFF_HYST_C,
                .sensor_min_c = IMU_TEMP_SENSOR_MIN_C,
                .sensor_max_c = IMU_TEMP_SENSOR_MAX_C,
                .pid =
                {
                    .kp = IMU_TEMP_PID_KP,
                    .ki = IMU_TEMP_PID_KI,
                    .kd = IMU_TEMP_PID_KD,
                    .d_alpha = 0.0f,
                    .sum_error_max = IMU_TEMP_PID_SUM_MAX,
                    .output_max = IMU_TEMP_PID_OUTPUT_MAX,
                },
                .enable = IMU_TEMP_CTRL_ENABLE,
            },
        },
    };
    INS_Init(&board_ins, &config);
}

/*--------------------------------------云台--------------------------------------*/
#define GIMBAL_FORCE_ZERO_OUTPUT       1U
#define STIR_OUTPUT_ENABLE             1U
//pitch限幅（关节角不是imu）
#define GIMBAL_PITCH_MIN_DEG          (-15.0f)
#define GIMBAL_PITCH_MAX_DEG          36.0f
//速度环角度环分频
#define GIMBAL_ANGLE_LOOP_DIV         5U
#define GIMBAL_SPEED_LOOP_DIV         1U
//用imu旋转到yaw系的角速度做闭环，yaw取z分量，pitch取y分量
#define GIMBAL_PITCH_SPEED_USE_GYRO   1U
#define GIMBAL_MS_PER_S               1000.0f

//连杆长度未测定没有使用用来动力学前馈的，dh参数表
#define GIMBAL_LINK_YAW_PITCH_M       0.0f
#define GIMBAL_LINK_PITCH_END_M       0.0f
#define GIMBAL_DH_ALPHA_PITCH_DEG     90.0f
#define GIMBAL_DH_ALPHA_END_DEG       90.0f
//PID参数，仅 Pitch
static const GimbalGainSet_t gimbalGain =
{
    .axis[GIMBAL_PITCH] =
    {
        .angle =
        {
            .kp = 3.0f,
            .ki = 0.002f * GIMBAL_ANGLE_LOOP_DIV,
            .kd = 0.0f,
            .d_alpha = 0.0f,
            .sum_error_max = 5000.0f / GIMBAL_ANGLE_LOOP_DIV,
            .output_max = 100.0f,
        },
        .speed =
        {
            .kp = 0.02f,
            .ki = 0.0f,
            .kd = 0.0f,
            .d_alpha = 0.4f,
            .sum_error_max = 0.0f,
            .output_max = 3.0f,
        },
    },
};

static void Module_GimbalInit(void)
{
    const GimbalConfig_t config =
    {
        .periph =
        {
            .pitch_can = &can_instances[SYSTEM_CAN2_INDEX],
        },
        .comm =
        {
            .cmd_queue = gimbalCmdQueue,
            .ins_queue = insMsgQueue,
        },
        .motor =
        {
            .pitch = &gimbalPitchMotor.base,
        },
        .state = {.init_state = GIMBAL_PROTECTED},
        .param =
        {
            .model =
            {
                .dh =
                {
                    {0.0f, 0.0f, 0.0f, 0.0f},
                    {GIMBAL_DH_ALPHA_PITCH_DEG, -GIMBAL_LINK_YAW_PITCH_M, 0.0f, 0.0f},
                    {GIMBAL_DH_ALPHA_END_DEG, GIMBAL_LINK_PITCH_END_M, 0.0f, 0.0f},
                },
            },
            .normal_gain = gimbalGain,
            .sniper_gain = gimbalGain,
            .pitch_min_deg = GIMBAL_PITCH_MIN_DEG,
            .pitch_max_deg = GIMBAL_PITCH_MAX_DEG,
            .angle_loop_div = GIMBAL_ANGLE_LOOP_DIV,
            .speed_loop_div = GIMBAL_SPEED_LOOP_DIV,
            .pitch_speed_use_gyro = GIMBAL_PITCH_SPEED_USE_GYRO,
            .period_s = (float)TASK_GIMBAL_PERIOD_MS / GIMBAL_MS_PER_S,
            .cmd_timeout_ms = GIMBAL_CMD_TIMEOUT_MS,
            .force_zero_output = GIMBAL_FORCE_ZERO_OUTPUT,
        },
    };
    Gimbal_Init(&gimbalInstance, &config);
}

/*--------------------------------------摩擦轮--------------------------------------*/
//转速
#define SHOOTER_FRIC_RPM              3110.0f
#define SHOOTER_STANDBY_RPM           (-200.0f)
/* 反馈连续 50 ms 没更新按失联 */
#define SHOOTER_FEEDBACK_TIMEOUT_CYCLES   (50U / TASK_SHOOTER_PERIOD_MS)

static void Module_ShooterInit(void)
{
    const ShooterConfig_t config =
    {
        .periph =
        {
            .can =
            {
                [SHOOTER_FRIC_LEFT] = &can_instances[SYSTEM_CAN1_INDEX],
                [SHOOTER_FRIC_RIGHT] = &can_instances[SYSTEM_CAN1_INDEX],
                [SHOOTER_FRIC_UP] = &can_instances[SYSTEM_CAN1_INDEX],
            },
        },
        .comm =
        {
            .cmd_queue = shooterCmdQueue,
            .debug_queue = debugMsgQueue,
        },
        .motor =
        {
            .wheel =
            {
                [SHOOTER_FRIC_LEFT] = &shooterFricMotor[SHOOTER_FRIC_LEFT].base,
                [SHOOTER_FRIC_RIGHT] = &shooterFricMotor[SHOOTER_FRIC_RIGHT].base,
                [SHOOTER_FRIC_UP] = &shooterFricMotor[SHOOTER_FRIC_UP].base,
            },
            .wheel_count = SHOOTER_FRIC_COUNT,
        },
        .state = {.init_state = SHOOTER_PROTECTED},
        .param =
        {
            .speed =
            {
                .kp = 17.5f,
                .ki = 0.0f,
                .kd = 12.5f,
                .d_alpha = 0.0f,
                .sum_error_max = 0.0f,
                .output_max = 8000.0f,
            },
            .fric_rpm = SHOOTER_FRIC_RPM,
            .standby_rpm = SHOOTER_STANDBY_RPM,
            .cmd_timeout_ms = SHOOTER_CMD_TIMEOUT_MS,
            .feedback_timeout_cycles = SHOOTER_FEEDBACK_TIMEOUT_CYCLES,
            .debug_channel = DEBUG_CHANNEL_SHOOTER_SPEED,
        },
    };
    Shooter_Init(&shooterInstance, &config);
}

/*--------------------------------------状态机--------------------------------------*/
//暂时用来测云台的最小状态机
//正常 yaw 每周期 ch2 * 1.0 deg、pitch 每周期 ch3 * 1.0 deg，换算成打满约 100 deg/s
//吊射 yaw 每周期 ch2 * 0.1 deg、pitch 每周期 ch3 * 0.06 deg，换算成打满约 10 / 6 deg/s 
#define STATE_NORMAL_YAW_RATE_DPS     100.0f
#define STATE_NORMAL_PITCH_RATE_DPS   100.0f
#define STATE_SNIPER_YAW_RATE_DPS     10.0f
#define STATE_SNIPER_PITCH_RATE_DPS   6.0f

static void Module_StateInit(void)
{
    const GimbalAmmoStateConfig_t config =
    {
        .periph = {.remote = &rc_receiver},
        .comm =
        {
            .cmd_queue = gimbalCmdQueue,
            .shooter_queue = shooterCmdQueue,
        },
        .state = {.init_state = GIMBAL_PROTECTED},
        .param =
        {
            .normal = {STATE_NORMAL_YAW_RATE_DPS, STATE_NORMAL_PITCH_RATE_DPS},
            .sniper = {STATE_SNIPER_YAW_RATE_DPS, STATE_SNIPER_PITCH_RATE_DPS},
            .remote_timeout_ms = REMOTE_TIMEOUT_MS,
        },
    };
    GimbalAmmoState_Init(&gimbalAmmoState, &config);
}

/*--------------------------------------入口--------------------------------------*/
/* 拨盘模块参数：底层电机对象由 Motor_Init 创建，这里只绑定模块总线和控制参数。 */
#define STIR_MODULE_CAN_INDEX       SYSTEM_CAN3_INDEX
#define STIR_MODULE_PMAX_RAD        106.76f
static void Module_StirInit(void)
{
    CanInstance_t *can = &can_instances[STIR_MODULE_CAN_INDEX];
    const StirConfig_t config = {
        .motor = &stirMotor.base, .can = can,
        .pocket_count = 6U, .preset_deg = 35.0f, .arrive_deg = 5.0f,
        .max_position_rad = STIR_MODULE_PMAX_RAD, .speed_rad_s = 5.0f,
        .reverse_deg = 20.0f, .reverse_ticks = 500U / TASK_SHOOTER_PERIOD_MS,
        .output_enable = STIR_OUTPUT_ENABLE,
        .block = {
            .speed_max_dps = MOTOR_RAD_TO_DEG, .torque_min_nm = 8.0f,
            .count_up = 10U * TASK_SHOOTER_PERIOD_MS,
            .count_down = TASK_SHOOTER_PERIOD_MS, .count_limit = 500U,
        },
    };
    Stir_Init(&stirInstance, &config);
}

void Module_Init(void)
{
    Module_MonitorInit();
    Module_InsInit();
    Module_GimbalInit();
    Module_ShooterInit();
    Module_StirInit();
    Module_StateInit();
}
