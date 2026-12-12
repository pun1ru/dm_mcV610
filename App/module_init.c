#include "module_init.h"

#include "LKMotor.h"
#include "host.h"
#include "monitor_actions.h"
#include "motor_init.h"
#include "station.h"
#include "system_define.h"
#include "system_instance.h"

#include <stddef.h>

/*--------------------------------------Station--------------------------------------*/
/*
 * 三个电机均为 MG8016E-i6。CAN 总线、节点 ID、零点、方向、DH、TCP、PD
 * 和重力参数都集中在这里；当前仅完成对象初始化和反馈绑定，不自动使能。
 */
#define STATION_DEFAULT_CYCLE_S         0.002f

/* DH 参数（改进型 DH）：{alpha(i-1) deg, a(i-1) m, d(i) m, theta_offset deg}，与上位机 robot_spec.py 的 _DH3 一致。 */
#define STATION_DH_J0                   {-90.0f, 0.0f, 0.1405f, 0.0f}
#define STATION_DH_J1                   {90.0f, 0.0f, 0.0815f, 0.0f}
#define STATION_DH_J2                   {-90.0f, 0.0f, -0.067f, 0.0f}

/* TCP 在第 3 关节坐标系下：平移 (+0.04581, 0, -0.29593) m；
 * TCP-x = -J3-Z，TCP-y = J3-Y，TCP-z = +J3-X。与上位机 TOOL3_XYZ_M / TOOL3_RPY_DEG 一致。 */
#define STATION_END_TO_TCP              \
    {                                   \
        {0.0f, 0.0f, 1.0f, 0.04581f},   \
        {0.0f, 1.0f, 0.0f, 0.0f},       \
        {-1.0f, 0.0f, 0.0f, -0.29593f}, \
        {0.0f, 0.0f, 0.0f, 1.0f},       \
    }

/* PD 增益在整机辨识和调参前保持 0；总输出按 MG8016E-i6 额定 12 N*m 限幅。 */
#define STATION_PD_GAIN_J0              {0.1f, 0.0f, 0.0f, 0.0f, 0.0f, 5.0f, 5.0f}
#define STATION_PD_GAIN_J1              {0.05f, 0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f}
#define STATION_PD_GAIN_J2              {0.05f, 0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f}

/* 3 自由度重力回归参数待辨识，先提供长度正确的零参数表。 */
static const float stationGravityPi[ARM_GRAVITY_PI_DIM_OF(STATION_JOINT_COUNT)] =
{
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
};
static const float stationGravityBeta[ARM_GRAVITY_BETA_DIM_OF(STATION_JOINT_COUNT)] =
{
    0.0f, 0.0f,
    0.0f, 0.0f,
};

/* 通用模板只实例化基础监控模块，具体业务模块在应用工程中继续添加。 */
static const MonitorTaskConfig_t monitorTasks[] =
{
    {
        .name = "CAN TX",
        .task_handle = &CanTransmitTaskHandle,
        .period_ms = TASK_CAN_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_CAN_TX_TIMEOUT_MS,
        .on_event = MonitorAction_OnTaskEvent,
        .context = NULL,
        .heartbeat = &can_tx_heartbeat,
    },
    {
        .name = "UART TX",
        .task_handle = &UartTransmitTaskHandle,
        .period_ms = TASK_UART_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_UART_TX_TIMEOUT_MS,
        .on_event = MonitorAction_OnTaskEvent,
        .context = NULL,
        .heartbeat = &uart_tx_heartbeat,
    },
    {
        .name = "Station",
        .task_handle = &StationTaskHandle,
        .period_ms = TASK_STATION_PERIOD_MS,
        .timeout_ms = MONITOR_STATION_TIMEOUT_MS,
        .on_event = MonitorAction_OnTaskEvent,
        .context = NULL,
        .heartbeat = &station_heartbeat,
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

static void Module_StationInit(void)
{
    const StationConfig_t config =
    {
        .periph =
        {
            .can =
            {
                [STATION_J0] = &can_instances[STATION_DEFAULT_CAN_INDEX],
                [STATION_J1] = &can_instances[STATION_DEFAULT_CAN_INDEX],
                [STATION_J2] = &can_instances[STATION_DEFAULT_CAN_INDEX],
            },
        },
        .motor =
        {
            .joint =
            {
                [STATION_J0] = &stationJ0Motor,
                [STATION_J1] = &stationJ1Motor,
                [STATION_J2] = &stationJ2Motor,
            },
            .motor_id =
            {
                [STATION_J0] = STATION_MOTOR_ID_J0,
                [STATION_J1] = STATION_MOTOR_ID_J1,
                [STATION_J2] = STATION_MOTOR_ID_J2,
            },
        },
        .state = {.init_state = STATION_PROTECTED},
        .param =
        {
            .kinematics_configured = 1U,
            .tcp_configured = 1U,
            .period_s = STATION_DEFAULT_CYCLE_S,
            .dh =
            {
                [STATION_J0] = STATION_DH_J0,
                [STATION_J1] = STATION_DH_J1,
                [STATION_J2] = STATION_DH_J2,
            },
            .end_to_tcp = STATION_END_TO_TCP,
            .zero_point = {STATION_ZERO_POINT_J0, STATION_ZERO_POINT_J1, STATION_ZERO_POINT_J2},
            .calibration_offset_deg =
            {
                STATION_CALIBRATION_OFFSET_J0,
                STATION_CALIBRATION_OFFSET_J1,
                STATION_CALIBRATION_OFFSET_J2,
            },
            .direction = {STATION_DIRECTION_J0, STATION_DIRECTION_J1, STATION_DIRECTION_J2},
            .limit =
            {
                [STATION_J0] = {.min_deg = -180.0f, .max_deg = 180.0f},
                [STATION_J1] = {.min_deg = -180.0f, .max_deg = 180.0f},
                [STATION_J2] = {.min_deg = -180.0f, .max_deg = 180.0f},
            },
            .gain =
            {
                [STATION_J0] = STATION_PD_GAIN_J0,
                [STATION_J1] = STATION_PD_GAIN_J1,
                [STATION_J2] = STATION_PD_GAIN_J2,
            },
            .gravity =
            {
                .enable = 0U,
                .use_beta = 1U,
                .sign = 1,
                .joint_mask = STATION_ALL_JOINTS_MASK,
                .g = ARM_GRAVITY_DEFAULT_G,
                .pi = stationGravityPi,
                .beta = stationGravityBeta,
                .payload_mass_kg = 0.0f,
                .payload_com_m = {0.0f, 0.0f, 0.0f},
            },
        },
    };
    const bool stationReady = Station_Init(&systemStation, &config);

    configASSERT(stationReady);
    (void)stationReady;
}

/*--------------------------------------上位机--------------------------------------*/
/* 协议同 smallOrange：收发共用 UART10，发送任务周期调 Host_Transmit，接收中断只校验并入队。
 * 目前只上报 3 关节状态并响应参数读取，不接受串口下发目标或力矩。 */
static void Module_HostInit(void)
{
    const HostConfig_t config =
    {
        .periph = {.uart = &uart_instances[SYSTEM_UART10_INDEX]},
        .param = {.state_divider = HOST_STATE_DIVIDER},
    };

    Host_InitStation(&hostInstance, &config, &systemStation);
    configASSERT(Host_BindUart(&hostInstance) == pdPASS);
}

void Module_Init(void)
{
    Module_MonitorInit();
    Module_StationInit();
    Module_HostInit();
}
