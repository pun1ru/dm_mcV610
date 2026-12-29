#include "system_init.h"
#include "system_monitor.h"
#include "system_define.h"
#include "system_instance.h"

/* 整机接线模式：单板由本地 DT7 控制；双板仅由 CAN3 底盘控制，断链保护。 */
#define ARM_BOARD_SINGLE  1U
#define ARM_BOARD_DUAL    2U
#define ARM_BOARD_MODE    ARM_BOARD_SINGLE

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

/* 腰电机 pre_enable 目标角度与位置速度模式速度上限（目标角为电机原生坐标 deg） */
#define ARM_WAIST_TARGET_DEG          0.0f
#define ARM_WAIST_SPEED_DPS           30.0f

/* 改进 DH：按 URDF 主要尺寸，忽略毫米级偏置。
 * 腰电机的 (-90,0,0) 行不在 Arm 的 7 轴 DH 链中（腰由 waist 位置速度控制单独处理），
 * 这里 J0~J6 对应原表后 7 行；a1/d1/d2/d3 实机标定后再修正。 */
/* 腰电机前置 DH 行：参数表第 0 行 (-90, 0, 0)，零点 raw 32767 对应 -90° */
#define BIG7AXIS_WAIST_DH             {-90.0f, 0.0f, 0.0f, -90.0f}
#define BIG7AXIS_DH_A1                0.3105f
/* 参数表里的符号 + 正数：-d1 = -0.14083 */
#define BIG7AXIS_DH_D1                0.14083f
#define BIG7AXIS_DH_D2                0.199f
#define BIG7AXIS_DH_D3                0.191f
/* α/a/d 表（字母均为正）：腰 (-90,0,0)；J0 (0,+a1,-d1)；J1 (+90,0,0)；
 * J2 (+90,0,+d2)；J3 (-90,0,0)；J4 (-90,0,+d3)；J5 (+90,0,0)；J6 (-90,0,0)。
 * θ_offset 依次：腰 -90，J0 +90，J1 +90，J2 0，J3 -90，J4 0，J5 0，J6 0。 */
#define BIG7AXIS_DH \
    { \
        {  0.0f, BIG7AXIS_DH_A1, -BIG7AXIS_DH_D1, 90.0f}, \
        { 90.0f, 0.0f, 0.0f, 90.0f}, \
        { 90.0f, 0.0f, BIG7AXIS_DH_D2, 0.0f}, \
        {-90.0f, 0.0f, 0.0f, -90.0f}, \
        {-90.0f, 0.0f, BIG7AXIS_DH_D3, 0.0f}, \
        { 90.0f, 0.0f, 0.0f, 0.0f}, \
        {-90.0f, 0.0f, 0.0f, 0.0f}, \
    }

/* 编码器零点 raw：腰 32767，J0~J6 见 BIG7AXIS_ZERO_POINTS。
 * θ_offset 见上方 DH 表；方向符号依次：腰 -，J0 -，J1 -，J2~J6 +，夹爪 +。 */
#define BIG7AXIS_PARAM_TBD            0.0f
#define BIG7AXIS_ZERO_TBD             0U
#define BIG7AXIS_DIRECTION_TBD        1
/* 末端 DH 坐标系 -> TCP：TCP 原点在末端 z 轴 +153 mm；TCP x 轴 = 末端 z 轴，
 * TCP z 轴 = 末端 y 轴，右手系下 TCP y 轴 = 末端 x 轴。 */
#define BIG7AXIS_END_TO_TCP           {{0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.153f}, {0.0f, 0.0f, 0.0f, 1.0f}}
#define BIG7AXIS_ZERO_POINTS          {39900U, 16323U, 45823U, 48820U, 13610U, 32767U, 32767U}
#define BIG7AXIS_DIRECTIONS           {-1, -1, 1, 1, 1, 1, 1}
/* J0~J5 实测 RAW 端点依次：10922~56458，11037~54321，3862~62046，11408~54028，4288~62500，23979~41350。
 * 角度按方向和 PMAX=3.14159 换算，向区间内取至 0.01°。 */
/* max_vel_dps：规划、位置指令变化率、匀速测试和反馈超速制动共用（deg/s），0 全部不限速。 */
/* J0~J5 每周期解析物理角；J6 直接读取驱动器多圈角并扣除零点，断电或丢反馈后由操作者检查线缆。 */
#define BIG7AXIS_LIMITS               { \
    [ARM_J0] = {.min_deg = -90.95f, .max_deg = 159.18f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J1] = {.min_deg = -208.73f, .max_deg = 29.03f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J2] = {.min_deg = -230.50f, .max_deg = 89.11f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J3] = {.min_deg = -205.51f, .max_deg = 6.48203f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J4] = {.min_deg = -51.20f, .max_deg = 268.56f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J5] = {.min_deg = -48.27f, .max_deg = 47.14f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_PHYSICAL}, \
    [ARM_J6] = {.min_deg = -360.0f, .max_deg = 360.0f, .max_vel_dps = 50.0f, .angle_mode = ARM_ANGLE_MULTI_TURN, .fixed_multi_limits = true}, \
}

/* 0：MCU 位置 PID + MIT 纯力矩帧；1：驱动器原生 MIT 位置 PD + MCU 前馈。
 * 只替换关节位置环；腰、夹爪、开环力矩和被测速轴不变。原生模式纯力矩限幅只约束 t_ff。
 * v_des：0 为零速阻尼，1 取限速后目标差分，非实测速度、非限速值。
 * 每行 {Kp (N*m/rad), Kd (N*m*s/rad), 位置力矩限幅, 纯力矩限幅}。原生模式不回退 MCU 位置 PID；参数无效时无位置保持，前馈仍有效。
 * DM 协议 Kp 0..500，Kd 0..5；位置控制必须有可编码的非零 Kd。 */
#define BIG7AXIS_NATIVE_MIT           1U
#define BIG7AXIS_MIT_TRACK_VEL        0U
#define ARM_MIT_GAIN_J0               {20.0f, 1.3f, 100.0f, 12.0f}
#define ARM_MIT_GAIN_J1               {18.0f, 1.3f, 100.0f, 12.0f}
#define ARM_MIT_GAIN_J2               {10.0f, 1.0f, 5.0f, 7.0f}
#define ARM_MIT_GAIN_J3               {12.0f, 1.5f, 5.0f, 7.0f}
#define ARM_MIT_GAIN_J4               {6.0f, 0.3f, 3.0f, 5.0f}
#define ARM_MIT_GAIN_J5               {10.0f, 0.2f, 3.0f, 5.0f}
#define ARM_MIT_GAIN_J6               {3.0f, 0.15f, 3.0f, 5.0f}

/* 软件 PID：kp, ki, kd, d_alpha, sum_error_max, 位置力矩限幅, 纯力矩限幅。
 * 两套参数末两项单位均为 N*m，独立限幅，相加为理论预算；0 仅关闭对应通道。
 * 位置限幅 / Kp 得最大误差（MIT 再转度），软件另限 PID 输出；MIT 不约束驱动器 D 项。
 * 纯力矩包括重力、摩擦、外力、速度测试和超速制动，合计后限幅。 */
#define ARM_GAIN_J0                   {0.35f, 0.0f, 7.0f, 0.0f, 0.0f, 12.0f, 12.0f}
#define ARM_GAIN_J1                   {0.3f, 0.0f, 8.0f, 0.0f, 0.0f, 12.0f, 12.0f}
#define ARM_GAIN_J2                   {0.7f, 0.0f, 5.0f, 0.0f, 0.0f, 7.0f, 7.0f}
#define ARM_GAIN_J3                   {0.7f, 0.0f, 5.0f, 0.0f, 0.0f, 7.0f, 7.0f}
#define ARM_GAIN_J4                   {0.5f, 0.0f, 5.0f, 0.0f, 0.0f, 5.0f, 5.0f}
#define ARM_GAIN_J5                   {0.5f, 0.0f, 5.0f, 0.0f, 0.0f, 5.0f, 5.0f}
#define ARM_GAIN_J6                   {0.5f, 0.0f, 5.0f, 0.0f, 0.0f, 5.0f, 5.0f}
/* ARM_SPD_TEST 速度 PID（deg/s -> N*m）：字段同上，最后一项不使用。 */
#define ARM_SPD_GAIN_J0               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J1               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J2               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J3               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J4               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J5               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_GAIN_J6               {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
/* 超速制动 PID（deg/s -> N*m）：kp, ki, kd, d_alpha, sum_error_max, output_max, 保留填 0。
 * 仅超出 max_vel_dps 时叠加反向力矩，计入当前模式的纯力矩限幅。 */
#define ARM_SPD_LIMIT_GAIN_J0         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J1         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J2         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J3         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J4         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J5         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_SPD_LIMIT_GAIN_J6         {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}

/* 匀速测试幅值（deg/s），按 J0..J6 排列，方向由 CH1 决定。 */
#define ARM_SPD_TARGET_DPS            {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}

#define BIG7AXIS_TRAJ_TARGETS         {BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD, BIG7AXIS_PARAM_TBD}

/* gravity_20261228_175355.csv：120 姿态，腰角按 0°，每行等效 hx、hy (kg*m)。 */
#define BIG7AXIS_GRAVITY_ENABLE 1U
#define BIG7AXIS_GRAVITY_MASK   0x1FU  /* 仅 J0~J4 输出重力前馈，保留 J5/J6 对上游关节的贡献 */
static const float s_big7GravityBeta[] = {
     0.0068561831f,  0.0086136887f, /* J0 */
     0.0609931340f, -0.6339411711f, /* J1 */
     0.0001996355f, -0.0387821962f, /* J2 */
     0.0213682702f,  0.2964596467f, /* J3 */
     0.0094539225f, -0.0183337312f, /* J4 */
    -0.0151931114f,  0.0230721647f, /* J5 */
     0.0015066088f, -0.0033920717f, /* J6 */
};
_Static_assert(sizeof(s_big7GravityBeta) / sizeof(float) == 2U * ARM_JOINT_NUM, "waist beta dimension");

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
                  .waist_motor = &armWaistMotor.base,
                  .tcp_motor = &armGripperMotor.base},
        .state = {.role = ARM_ROLE, .init_state = ARM_PROTECTED},
        .param =
        {
            .joint_count = ARM_JOINT_NUM,
            .use_differential = false,
            .dh = BIG7AXIS_DH,
            .end_to_tcp = BIG7AXIS_END_TO_TCP,
            .zero_point = BIG7AXIS_ZERO_POINTS,
            .direction = BIG7AXIS_DIRECTIONS,
            .limit = BIG7AXIS_LIMITS,
            .native_mit = BIG7AXIS_NATIVE_MIT,
            .mit_track_velocity = BIG7AXIS_MIT_TRACK_VEL,
            .mit_gain = {ARM_MIT_GAIN_J0, ARM_MIT_GAIN_J1, ARM_MIT_GAIN_J2, ARM_MIT_GAIN_J3,
                         ARM_MIT_GAIN_J4, ARM_MIT_GAIN_J5, ARM_MIT_GAIN_J6},
            .gain =
            {
                [ARM_J0] = ARM_GAIN_J0,
                [ARM_J1] = ARM_GAIN_J1,
                [ARM_J2] = ARM_GAIN_J2,
                [ARM_J3] = ARM_GAIN_J3,
                [ARM_J4] = ARM_GAIN_J4,
                [ARM_J5] = ARM_GAIN_J5,
                [ARM_J6] = ARM_GAIN_J6,
            },
            .speed_gain =
            {
                [ARM_J0] = ARM_SPD_GAIN_J0,
                [ARM_J1] = ARM_SPD_GAIN_J1,
                [ARM_J2] = ARM_SPD_GAIN_J2,
                [ARM_J3] = ARM_SPD_GAIN_J3,
                [ARM_J4] = ARM_SPD_GAIN_J4,
                [ARM_J5] = ARM_SPD_GAIN_J5,
                [ARM_J6] = ARM_SPD_GAIN_J6,
            },
            .speed_limit_gain =
            {
                [ARM_J0] = ARM_SPD_LIMIT_GAIN_J0,
                [ARM_J1] = ARM_SPD_LIMIT_GAIN_J1,
                [ARM_J2] = ARM_SPD_LIMIT_GAIN_J2,
                [ARM_J3] = ARM_SPD_LIMIT_GAIN_J3,
                [ARM_J4] = ARM_SPD_LIMIT_GAIN_J4,
                [ARM_J5] = ARM_SPD_LIMIT_GAIN_J5,
                [ARM_J6] = ARM_SPD_LIMIT_GAIN_J6,
            },
            .speed_target_dps = ARM_SPD_TARGET_DPS,
            .waist = {.target_deg = ARM_WAIST_TARGET_DEG,
                      .speed_dps = ARM_WAIST_SPEED_DPS},
            .waist_dh = BIG7AXIS_WAIST_DH,
            .gravity = {.enable = BIG7AXIS_GRAVITY_ENABLE, .sign = 1, .g = 9.81f,
                        .joint_mask = BIG7AXIS_GRAVITY_MASK, .waist_beta = s_big7GravityBeta},
            .traj = {.duration_s = 1.0f, .cycle_s = ARM_CYCLE_S,
                     .end_abs_deg = BIG7AXIS_TRAJ_TARGETS},
        },
    };
    const bool armReady = Arm_Init(&armInstance, &config);
    configASSERT(armReady);
    /* 腰电机反馈单独绑定 CAN2，非保护状态由 Arm_WaistControl 控制 */
    (void)Motor_BindCan(&armWaistMotor.base, can2);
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
