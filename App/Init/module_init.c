#include "system_init.h"

#include "system_monitor.h"
#include "system_define.h"
#include "system_instance.h"

#include "tim.h"
#include <stddef.h>

/* Krab 外设挂载，电机注册与模块反馈绑定共用同一总线配置。 */
#define KRAB_WHEEL_CAN_INDEX          SYSTEM_CAN1_INDEX
#define KRAB_JOINT_CAN_INDEX          SYSTEM_CAN2_INDEX
#define KRAB_SUPER_CAP_CAN_INDEX      SYSTEM_CAN3_INDEX
#define KRAB_SUPER_CAP_RX_ID          0x211U  // 电容板 -> 主控：状态反馈
#define KRAB_SUPER_CAP_TX_ID          0x200U  // 主控 -> 电容板：功率限制，板端 ROBOT_TYPE=1；2 时改为 0x2FF
#define KRAB_WHEEL_OUTPUT_ENABLE      1U      // 0：保留解算，组帧发送零电流；1：允许行走电机输出

const KrabPeriph_t krabPeriph = {
    .can = &can_instances[KRAB_WHEEL_CAN_INDEX],
    .joint_can = &can_instances[KRAB_JOINT_CAN_INDEX],
    .super_cap_can = &can_instances[KRAB_SUPER_CAP_CAN_INDEX],
    .super_cap_rx_id = KRAB_SUPER_CAP_RX_ID,
    .super_cap_tx_id = KRAB_SUPER_CAP_TX_ID,
};

/*--------------------------------------Krab 参数--------------------------------------*/
// 轮心到车体中心的前后、左右距离及有效轮半径（m）
#define KRAB_HALF_LENGTH_M             0.200f
#define KRAB_HALF_WIDTH_M              0.200f
#define KRAB_WHEEL_RADIUS_M            0.076f

// 各轮速度环：{kp, kd, d_alpha}，误差单位为电机轴 RPM。
#define KRAB_FL_SPEED_PD               {8.0f, 2.0f, 0.0f}
#define KRAB_FR_SPEED_PD               {8.0f, 2.0f, 0.0f}
#define KRAB_BR_SPEED_PD               {7.0f, 1.5f, 0.0f}
#define KRAB_BL_SPEED_PD               {7.0f, 1.5f, 0.0f}
#define KRAB_FEEDFORWARD_RAW_PER_MPS   1500.0f
#define KRAB_CURRENT_LIMIT_RAW         16000.0f  // C620 协议值，不是 A

// 电容电压、功率上限及误差阈值为起调值，使用前按实物修改。
#define KRAB_BASE_POWER_W              70.0f     // 电容掉线时的基础预算 裁判系统功率
#define KRAB_CAP_TARGET_V              18.0f
#define KRAB_CAP_KP_W_PER_V            10.0f
#define KRAB_POWER_MIN_W               15.0f
#define KRAB_POWER_MAX_W               100.0f
#define KRAB_CAP_MAX_VALID_V           24.0f
#define KRAB_CAP_TIMEOUT_MS            100U

// 大 P 分配：四轮绝对转速误差之和，低于下限按需求功率分配，高于上限按误差分配。
#define KRAB_ERROR_LOW_RPM             200.0f
#define KRAB_ERROR_HIGH_RPM            2000.0f
#define KRAB_POWER_MODEL               CHASSIS_POWER_M3508_INIT

// 抬腿关节按 CAN ID 编号：J1 右后，J2 右前，J3 左前，J4 左后。
#define KRAB_ZERO_J1                  59548U
#define KRAB_ZERO_J2                  45965U
#define KRAB_ZERO_J3                  15684U
#define KRAB_ZERO_J4                  31385U

#define KRAB_DIRECTION_J1             1
#define KRAB_DIRECTION_J2             (-1)
#define KRAB_DIRECTION_J3             1
#define KRAB_DIRECTION_J4             (-1)

// 零点与方向修正后的关节角范围 {min_deg, max_deg}。
#define KRAB_LIMIT_J1                 {0.0f, 280.0f}
#define KRAB_LIMIT_J2                 {0.0f, 280.0f}
#define KRAB_LIMIT_J3                 {0.0f, 280.0f}
#define KRAB_LIMIT_J4                 {0.0f, 280.0f}

// First Follow: logical reverse speed (deg/s), torque (N*m), time (ms).
#define KRAB_HOME_SPEED_DPS           (-40.0f)
#define KRAB_HOME_SPEED_GAIN          {0.10f, 0.0f, 0.0f, 0.0f, 0.0f, 4.0f}
#define KRAB_HOME_STALL_DPS           5.0f
#define KRAB_HOME_STALL_NM            2.0f  // Must not exceed speed PID output_max.
#define KRAB_HOME_STALL_MS            350U
#define KRAB_HOME_TIMEOUT_MS          20000U
#define KRAB_HOME_RX_TIMEOUT_MS       30U

#define KRAB_FOLLOW_ANGLE_DEG         20.0f
#define KRAB_STAIR1_FRONT_ANGLE_DEG   190.0f
#define KRAB_STAIR1_REAR_ANGLE_DEG    260.0f
#define KRAB_STAIR1_REAR_FF_NM        2.0f
#define KRAB_STAIR2_FRONT_ANGLE_DEG   120.0f
#define KRAB_STAIR2_REAR_ANGLE_DEG    20.0f
#define KRAB_STAIR3_FRONT_ANGLE_DEG   20.0f
#define KRAB_STAIR3_REAR_ANGLE_DEG    20.0f
#define KRAB_FOLLOW_RATE_DPS          60.0f

// kp, ki, kd, d_alpha, sum_error_max, output_max (deg -> N*m)
#define KRAB_GAIN_J1                  {0.9f, 0.0f, 5.0f, 0.0f, 0.0f, 12.0f}
#define KRAB_GAIN_J2                  {0.9f, 0.0f, 5.0f, 0.0f, 0.0f, 12.0f}
#define KRAB_GAIN_J3                  {0.9f, 0.0f, 5.0f, 0.0f, 0.0f, 12.0f}
#define KRAB_GAIN_J4                  {0.9f, 0.0f, 5.0f, 0.0f, 0.0f, 12.0f}

const KrabJointParam_t krabJointParam[KRAB_WHEEL_COUNT] = {
    [KRAB_BR] = {KRAB_ZERO_J1, KRAB_DIRECTION_J1, KRAB_LIMIT_J1, KRAB_GAIN_J1},
    [KRAB_FR] = {KRAB_ZERO_J2, KRAB_DIRECTION_J2, KRAB_LIMIT_J2, KRAB_GAIN_J2},
    [KRAB_FL] = {KRAB_ZERO_J3, KRAB_DIRECTION_J3, KRAB_LIMIT_J3, KRAB_GAIN_J3},
    [KRAB_BL] = {KRAB_ZERO_J4, KRAB_DIRECTION_J4, KRAB_LIMIT_J4, KRAB_GAIN_J4},
};

static void Module_KrabInit(void)
{
    KrabConfig_t config = {
        .periph = krabPeriph,
        .comm = {
            .cmd_queue = robotChassisQueue,
            .cmd_timeout_ms = 5U * TASK_ROBOT_PERIOD_MS,
        },
        .param = {
            .joint = krabJointParam,
            .home = {
                .speed_dps = KRAB_HOME_SPEED_DPS, .gain = KRAB_HOME_SPEED_GAIN,
                .stall_dps = KRAB_HOME_STALL_DPS,
                .stall_nm = KRAB_HOME_STALL_NM, .stall_ms = KRAB_HOME_STALL_MS,
                .timeout_ms = KRAB_HOME_TIMEOUT_MS, .rx_timeout_ms = KRAB_HOME_RX_TIMEOUT_MS,
            },
            .stair1_rear_ff_nm = KRAB_STAIR1_REAR_FF_NM,
            .pose_deg = {
                [KRAB_JOINT_FOLLOW] = {KRAB_FOLLOW_ANGLE_DEG, KRAB_FOLLOW_ANGLE_DEG},
                [KRAB_JOINT_STAIR1] = {KRAB_STAIR1_FRONT_ANGLE_DEG, KRAB_STAIR1_REAR_ANGLE_DEG},
                [KRAB_JOINT_STAIR2] = {KRAB_STAIR2_FRONT_ANGLE_DEG, KRAB_STAIR2_REAR_ANGLE_DEG},
                [KRAB_JOINT_STAIR3] = {KRAB_STAIR3_FRONT_ANGLE_DEG, KRAB_STAIR3_REAR_ANGLE_DEG},
            },
            .follow_rate_dps = KRAB_FOLLOW_RATE_DPS,
            .wheel_output_enabled = (KRAB_WHEEL_OUTPUT_ENABLE == 1U),
            .geometry = {
                .half_length_m = KRAB_HALF_LENGTH_M,
                .half_width_m = KRAB_HALF_WIDTH_M,
            },
            .wheel_radius_m = KRAB_WHEEL_RADIUS_M,
            .power_limit_w = KRAB_BASE_POWER_W,
            .energy = {
                .target_v = KRAB_CAP_TARGET_V,
                .kp_w_per_v = KRAB_CAP_KP_W_PER_V,
                .min_w = KRAB_POWER_MIN_W,
                .max_w = KRAB_POWER_MAX_W,
                .max_valid_v = KRAB_CAP_MAX_VALID_V,
                .timeout_ms = KRAB_CAP_TIMEOUT_MS,
            },
            .allocation = {
                .error_low_rpm = KRAB_ERROR_LOW_RPM,
                .error_high_rpm = KRAB_ERROR_HIGH_RPM,
            },
            .power_model = KRAB_POWER_MODEL,
            .feedforward_raw_per_mps = KRAB_FEEDFORWARD_RAW_PER_MPS,
            .current_limit_raw = KRAB_CURRENT_LIMIT_RAW,
            .speed = {
                [KRAB_FL] = KRAB_FL_SPEED_PD,
                [KRAB_FR] = KRAB_FR_SPEED_PD,
                [KRAB_BR] = KRAB_BR_SPEED_PD,
                [KRAB_BL] = KRAB_BL_SPEED_PD,
            },
        },
    };
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        config.motor.wheel[i] = &krabWheelMotors[i];
        config.motor.joint[i] = &krabJointMotors[i];
    }
    const bool initialized = Krab_Init(&krabInstance, &config);
    configASSERT(initialized);
}

#define INS_MADGWICK_BETA 0.05f

/* IMU 温控：PID 参数沿用旧 imu_temp_ctrl，目标 50℃，70℃ 超温硬关断（回落到 65℃ 恢复），
 * 传感器量程按 BMI088 的 -40~125℃ 判断有效；输出脉冲上限沿用旧的 500 */
#define IMU_TEMP_CTRL_ENABLE          0U        // 确认加热回路后再开启，开启时避免断点暂停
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

static void Module_B2BInit(void)
{
    B2BConfig_t config = {
        .can = &can_instances[SYSTEM_CAN3_INDEX],
        .role = B2B_ROLE_CHASSIS,
        .param = B2B_ParamDefault(),
    };
    config.param.imu_ms = TASK_INS_PERIOD_MS;
    config.param.referee_ms = 100U;
    const bool initialized = B2B_Init(&b2bInstance, &config);
    configASSERT(initialized);
}

static const MonitorTaskConfig_t monitorTasks[] =
{
    {
        .name = "CAN TX",
        .task_handle = &CanTransmitTaskHandle,
        .period_ms = TASK_CAN_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_CAN_TX_TIMEOUT_MS,
        .on_event = SystemMonitor_OnTaskEvent,
        .context = NULL,
        .heartbeat = &can_tx_heartbeat,
    },
    {
        .name = "UART TX",
        .task_handle = &UartTransmitTaskHandle,
        .period_ms = TASK_UART_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_UART_TX_TIMEOUT_MS,
        .on_event = SystemMonitor_OnTaskEvent,
        .context = NULL,
        .heartbeat = &uart_tx_heartbeat,
    },
    {
        .name = "Robot",
        .task_handle = &RobotTaskHandle,
        .period_ms = TASK_ROBOT_PERIOD_MS,
        .timeout_ms = MONITOR_ROBOT_TIMEOUT_MS,
        .on_event = SystemMonitor_OnTaskEvent,
        .context = NULL,
        .heartbeat = &robot_heartbeat,
    },
    {
        .name = "INS",
        .task_handle = &INSTaskHandle,
        .period_ms = TASK_INS_PERIOD_MS,
        .timeout_ms = MONITOR_INS_TIMEOUT_MS,
        .on_event = SystemMonitor_OnTaskEvent,
        .context = NULL,
        .heartbeat = &ins_heartbeat,
    },
    {
        .name = "KrabChassis",
        .task_handle = &KrabChassisTaskHandle,
        .period_ms = TASK_KRAB_PERIOD_MS,
        .timeout_ms = MONITOR_KRAB_TIMEOUT_MS,
        .on_event = SystemMonitor_OnTaskEvent,
        .context = NULL,
        .heartbeat = &krab_heartbeat,
    },
};

static void Module_MonitorInit(void)
{
    const MonitorConfig_t config =
    {
        .comm = {.monitor_task = &MonitorTaskHandle},
        .param =
        {
            .sample_period_ms = TASK_MONITOR_LOOP_PERIOD_MS,
            .task_count =
                (uint8_t)(sizeof(monitorTasks) / sizeof(monitorTasks[0])),
            .tasks = monitorTasks,
        },
    };
    configASSERT(Monitor_Init(&systemMonitor, &config) == pdPASS);
}

void Module_Init(void)
{
    Module_KrabInit();
    Module_InsInit();
    Module_B2BInit();
    Module_MonitorInit();
}
