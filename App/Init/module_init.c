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

/*--------------------------------------六轴臂--------------------------------------*/
#define ARM_JOINT_NUM                 6U
//六轴臂作为被控的从机，接收主机（自定义控制器）遥控
#define ARM_ROLE                      ARM_ROLE_SERVANT

#define ARM_DH_J0                     {0.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J1                     {-90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J2                     {0.0f, 0.36f, 0.0f, 0.0f}
#define ARM_DH_J3                     {-90.0f, 0.02f, 0.36695f, 0.0f}
#define ARM_DH_J4                     {90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J5                     {-90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_END_TO_TCP                \
    {                                 \
        {0.0f, 0.0f, 1.0f, 0.0f},     \
        {0.0f, -1.0f, 0.0f, 0.0f},    \
        {1.0f, 0.0f, 0.0f, 0.10645f}, \
        {0.0f, 0.0f, 0.0f, 1.0f},     \
    }
#define ARM_ZERO_J0                   51003U
#define ARM_ZERO_J1                   40956U
#define ARM_ZERO_J2                   36118U
#define ARM_ZERO_J3                   65139U
#define ARM_ZERO_J4                   31785U
#define ARM_ZERO_J5                   55087U
//关节 +q 方向相对编码器计数方向的符号：+1 编码器增大，-1 编码器减小。
//只影响 Arm 层观测角的正负，不改变驱动层力矩/电机的 inverse。两个要一起改 pid才对
#define ARM_DIRECTION_J0              (-1)
#define ARM_DIRECTION_J1              1
#define ARM_DIRECTION_J2              (-1)
#define ARM_DIRECTION_J3              1
#define ARM_DIRECTION_J4              (-1)
#define ARM_DIRECTION_J5              (-1)

#define ARM_LIMIT_J0                  {(-360.5f), 360.5f, 40.0f}
#define ARM_LIMIT_J1                  {(-173.0f), (-80.0f), 40.0f}
#define ARM_LIMIT_J2                  {(-92.0f), 74.0f, 40.0f}
#define ARM_LIMIT_J3                  {(-360.0f), 360.0f, 40.0f}
#define ARM_LIMIT_J4                  {(-90.0f), 90.0f, 40.0f}
#define ARM_LIMIT_J5                  {(-360.0f), 360.0f, 40.0f}

//关节 PID 参数，每行：kp, ki, kd, d_alpha, sum_error_max, output_max, total_output_max，单位 deg -> N*m
//初始全 0：输出恒为 0，使能后也不出力矩，整定后再填
// J0 MG8016-i6: both PID gains and torque limits x6 for output-shaft Nm; error limits unchanged.
#define ARM_GAIN_J0                   {1.2f, 0.0f, 24.0f, 0.0f, 0.0f, 24.0f, 24.0f}
#define ARM_GAIN_J1                   {1.1f, 0.0f, 16.0f, 0.0f, 0.0f, 20.0f, 20.0f}
#define ARM_GAIN_J2                   {0.9f, 0.0f, 14.0f, 0.0f, 0.0f, 10.0f, 10.0f}
#define ARM_GAIN_J3                   {0.15f, 0.0f, 1.5f, 0.0f, 0.0f, 4.0f, 4.0f}
#define ARM_GAIN_J4                   {0.1f, 0.0001f, 1.0f, 0.0f, 2000.0f, 2.0f, 2.0f}
#define ARM_GAIN_J5                   {0.1f, 0.0001f, 1.0f, 0.0f, 2000.0f, 2.0f, 2.0f}

//ARM_SPD_TEST（摩擦辨识匀速测试）速度环，每行：kp, ki, kd, d_alpha, sum_error_max, output_max, total_output_max（后者不使用）
//单位 deg/s -> N*m，积分按周期累加误差，ki * sum_error_max 即积分项上限。
#define ARM_SPD_GAIN_J0               {0.06f, 0.0006f, 0.0f, 0.0f, 3750.0f, 24.0f, 24.0f}
#define ARM_SPD_GAIN_J1               {0.08f, 0.0008f, 0.0f, 0.0f, 3000.0f, 20.0f, 20.0f}
#define ARM_SPD_GAIN_J2               {0.03f, 0.0003f, 0.0f, 0.0f, 3000.0f, 10.0f, 10.0f}
#define ARM_SPD_GAIN_J3               {0.02f, 0.0002f, 0.0f, 0.0f, 3750.0f, 4.0f, 4.0f}
#define ARM_SPD_GAIN_J4               {0.01f, 0.0001f, 0.0f, 0.0f, 4000.0f, 2.0f, 2.0f}
#define ARM_SPD_GAIN_J5               {0.020f, 0.00012f, 0.0f, 0.0f, 4000.0f, 2.0f, 2.0f}
//ARM_SPD_TEST 匀速目标幅值 deg/s，J0..J5 顺序，方向由遥控器 CH1 正负决定
#define ARM_SPD_TARGET_DPS            {10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f}

#define ARM_GRAVITY_ENABLE            1U        //0：不计算，也不会有任何前馈
#define ARM_GRAVITY_USE_BETA          1U        //1：用 beta（正式控制）；0：用 pi（核对用）
//前馈符号相对 dU/dq：+1 同号；若实测悬停时关节往重力方向塌，把它改成 -1（只在 Arm_GravityUpdate 里乘一次）
#define ARM_GRAVITY_SIGN              1
#define ARM_GRAVITY_G                 9.81f
//末端夹持负载（夹爪 HELD 时才叠加重力前馈）：夹爪自重已含在拟合里，这里只填被夹物体
#define ARM_GRAVITY_PAYLOAD_KG        0.4f
//负载质心在最后一个 DH 连杆坐标系下的位置 m [x, y, z]：暂取 TCP，即 ARM_END_TO_TCP 的平移 (0, 0, 0.10645)；
//如果实际夹持点和 TCP 不重合，按被夹物体质心实测修改，要和 ARM_END_TO_TCP 的平移保持一致
#define ARM_GRAVITY_PAYLOAD_COM_M     {0.0f, 0.0f, 0.10645f}
//各轴单独开关：1 = 该轴叠加重力前馈
#define ARM_GRAVITY_EN_J0             0U
#define ARM_GRAVITY_EN_J1             1U
#define ARM_GRAVITY_EN_J2             1U
#define ARM_GRAVITY_EN_J3             0U
#define ARM_GRAVITY_EN_J4             1U
#define ARM_GRAVITY_EN_J5             0U
#define ARM_GRAVITY_JOINT_MASK        ((ARM_GRAVITY_EN_J0 << 0) | (ARM_GRAVITY_EN_J1 << 1) | (ARM_GRAVITY_EN_J2 << 2) | \
                                       (ARM_GRAVITY_EN_J3 << 3) | (ARM_GRAVITY_EN_J4 << 4) | (ARM_GRAVITY_EN_J5 << 5))

//摩擦补偿：tau = Fc*SignSmooth(omega, eps) + Fv*omega，omega 为电机角速度 deg/s
//数值来自 friction_fit 合并拟合
#define ARM_FRICTION_ENABLE           0U        //0：不计算，也不会有任何前馈
//各轴单独开关：1 = 该轴叠加摩擦前馈，默认全关，验证一个开一个
#define ARM_FRICTION_EN_J0            0U
#define ARM_FRICTION_EN_J1            1U
#define ARM_FRICTION_EN_J2            1U
#define ARM_FRICTION_EN_J3            1U
#define ARM_FRICTION_EN_J4            0U
#define ARM_FRICTION_EN_J5            0U
#define ARM_FRICTION_JOINT_MASK       ((ARM_FRICTION_EN_J0 << 0) | (ARM_FRICTION_EN_J1 << 1) | (ARM_FRICTION_EN_J2 << 2) | \
                                       (ARM_FRICTION_EN_J3 << 3) | (ARM_FRICTION_EN_J4 << 4) | (ARM_FRICTION_EN_J5 << 5))
//库仑摩擦 Fc，N*m，J0..J5
#define ARM_FRICTION_COULOMB          {0.128f, 0.564f, 0.296f, 0.493f, 0.348f, 0.749f}
//粘滞摩擦 Fv，N*m/(deg/s)，J0..J5
#define ARM_FRICTION_VISCOUS          {0.0003f, 0.0024f, 0.0052f, 0.0024f, 0.0002f, 0.0f}

#define ARM_FRICTION_SMOOTH_DPS       {8.0f, 8.0f, 8.0f, 8.0f, 8.0f, 8.0f}
//速度一阶低通旧值权重，0 为不滤波，越接近 1 越平滑
#define ARM_FRICTION_SPEED_FILTER_ALPHA {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}

//Arm 任务周期（秒）：唯一来源是 system_define.h 的 TASK_ARM_PERIOD_MS，轨迹和夹爪的周期都取它，不要再单独写数值
#define ARM_CYCLE_S                   ((float)TASK_ARM_PERIOD_MS / 1000.0f)

//夹爪状态机（tcp_motor，DM-J4310 MIT 力矩口径 N*m）：松开 / 抓取中 / 抓取成功，数值均为占位，实机标定后改
#define ARM_GRIPPER_GRASP_TORQUE_NM   0.5f      //抓取中输出的正力矩
#define ARM_GRIPPER_HOLD_TORQUE_NM    0.5f      //抓取成功后保持的正力矩
#define ARM_GRIPPER_RELEASE_TORQUE_NM 0.3f      //松开输出 -该值
#define ARM_GRIPPER_STALL_SPEED_DPS   3.0f     //堵转速度阈值 deg/s，|omega| 小于它算堵转
#define ARM_GRIPPER_RANGE_MIN_DEG     -180.0f     //合适到位区间下限，夹爪电机多圈角 deg
#define ARM_GRIPPER_RANGE_MAX_DEG     180.0f     //合适到位区间上限
#define ARM_GRIPPER_STALL_TIME_S      0.5f      //区间内堵转持续多久判定抓取成功；成功后条件丢失持续多久判定脱落
#define ARM_GRIPPER_GRASP_TIMEOUT_S   1.0f      //抓取中超时未成功回松开

//ARM_FORCE_TEST（力矩测试）：摇杆超过阈值时 TCP 系 X / Y / Z 轴各输出 ±该值，三轴共用，单位 N*m
#define ARM_FORCE_TEST_TORQUE_CFG_NM  1.0f

/* 固定圆：旧版实际 X 偏移为 100 - 169 - 75 = -144 mm，未使用旧 130 mm 宏。 */
#define ARM_AUTO3_RADIUS_M            0.144f      //圆心沿翻转后的 -X
#define ARM_AUTO3_RATE_DPS            20.0f   //CH1 满杆时绕杆角速度
#define ARM_AUTO3_MAX_POS_ERR_M       0.02f   //位置误差超过该值时暂停推进圆周角

/* AUTO2：入口 TCP 到圆心在正交化后的核心 XZ 平面内，半径 180 mm。 */
#define ARM_AUTO2_CENTER_X_M          (-0.144f)
#define ARM_AUTO2_CENTER_Z_M          0.108f
#define ARM_AUTO2_RATE_DPS            20.0f       //CH1 满杆时圆周角速度
#define ARM_AUTO2_MAX_POS_ERR_M       0.02f       //位置误差超过该值时暂停推进圆周角

/* ARM_AUTO1：科技核心初始对准 + 沿科技核心 z 轴直线探测参数 */
#define ARM_AUTO1_RATE_MPS            0.03f       //CH1 满杆时沿 core_z 正方向的指令线速度
#define ARM_AUTO1_SAMPLE_STEP_M       0.001f      //反馈 TCP 离入口距离每增加 1 mm 采样一次
#define ARM_AUTO1_MIN_TRAVEL_M        0.003f      //位移小于该值时方向观测不可靠，跳过本周期更新
#define ARM_AUTO1_MAX_POS_ERR_M       0.02f       //仅 IK 内部残差超限暂停，反馈位置误差只监测
#define ARM_AUTO1_FF_FORCE_CFG_N      12.0f        //CH1 推进时沿 core_z 正方向的前馈力（N）

static const float armGravityPi[ARM_GRAVITY_PI_DIM_OF(ARM_JOINT_NUM)] = {
    0.0f, 0.0f, 0.0f, 0.0f,                                      //link0
    1.01429873f, -0.0280026298f, 0.0f, 0.0f,                     //link1
    0.0408620507f, 0.100246267f, 0.0f, 0.365147542f,             //link2
    0.00184132678f, -0.00124296332f, 0.100246267f, 0.40275015f,  //link3
    0.00416227519f, 0.00368125515f, 0.00124296332f, 0.40275015f, //link4
    -0.0081297544f, 0.00413630377f, 0.00368125515f, 0.40275015f, //link5
};
//beta 顺序对应 ARM_GRAVITY_BETA_SEL = {4,5,8,9,12,13,16,17,20,21}，即 link1~5 的 [m*cx, m*cy]
static const float armGravityBeta[ARM_GRAVITY_BETA_DIM_OF(ARM_JOINT_NUM)] = {
    1.580722f, -0.0280026298f,       //link1
    0.0650270597f, 0.643860036f,     //link2
    0.00184132678f, -0.00248592663f, //link3
    0.00416227519f, 0.00736251029f,  //link4
    -0.0081297544f, 0.00413630377f,  //link5
};

//数值逆解
#define ARM_IK_DAMPING                0.03      //阻尼参数，越大越不容易发散，但收敛慢
#define ARM_IK_ORIENTATION_LENGTH_M   1.0       //姿态误差到位置误差的系数
#define ARM_IK_NULLSPACE_GAIN         0.02      //零空间权重
#define ARM_IK_MAX_STEP_DEG           0.1       //每关节每周期最大转角，2 ms 周期下约 50 °/s
#define ARM_IK_MAX_POS_ERR_M          0.01      //每次求解的最大误差
#define ARM_IK_MAX_ROT_ERR_RAD        0.05      //每次求解最大的姿态误差
#define ARM_IK_WEIGHT_FLOOR           1e-3      //关节权重下限，防止0
#define ARM_IK_CONVERGED_POS_M        5e-4      //位置收敛误差
#define ARM_IK_CONVERGED_ROT_RAD      2e-3      //姿态收敛误差
#define ARM_IK_MAX_LIMIT_PASSES       4         //关节越位最大次数
#define ARM_IK_MAX_LEAD_DEG           1000.0    //指令领先实测角的上限
#define ARM_IK_WEIGHT                 {1.0f, 1.0f, 1.0f, 1.0f, 0.5f, 0.5f}  //关节权重，越大越不愿动
#define ARM_IK_SING_ANGLE_DEG         3.0f      //腕/肘接近奇异角度（pitch 距 0/180 小于它）
#define ARM_IK_SING_RADIUS_M          0.01f     //六轴肩奇异：腕心距 J0 轴线小于它

//ARM_TRAJ：总耗时 T（秒，所有关节共用，峰值速度 = 1.5 * 该关节位移 / T）和更新周期（必须与 Arm 任务周期一致，当前 2 ms）
#define ARM_TRAJ_DURATION_S           2.0f
//ARM_TRAJ / ARM_TRAJ_CART 的测试终点，J0..J5 顺序，单位 deg，按单圈绝对角解释；笛卡尔终点位姿由它按 DH 表正解得到
#define ARM_TRAJ_END_ABS_DEG          {0.0f, -150.0f, 60.0f, 0.0f, 0.0f, 0.0f}

//J0~J2 在 CAN2，J3~J5 和夹爪在 CAN1，反馈在 Arm_Init 里绑到对应 CAN
static void Module_ArmInit(void)
{
    CanInstance_t *can1 = &can_instances[SYSTEM_CAN1_INDEX];
    CanInstance_t *can2 = &can_instances[SYSTEM_CAN2_INDEX];

    const ArmConfig_t config =
    {
        .periph =
        {
            .can =
            {
                [ARM_J0] = can2,
                [ARM_J1] = can2,
                [ARM_J2] = can2,
                [ARM_J3] = can1,
                [ARM_J4] = can1,
                [ARM_J5] = can1,
                [ARM_J6] = can1,
            },
        },
        .motor =
        {
            .joint =
            {
                [ARM_J0] = &armJ0Motor.base,
                [ARM_J1] = &armJ1Motor.base,
                [ARM_J2] = &armJ2Motor.base,
                [ARM_J3] = &armJ3Motor.base,
                [ARM_J4] = &armJ4Motor.base,
                [ARM_J5] = &armJ5Motor.base,
            },
            .tcp_motor = &armGripperMotor.base,
        },
        .state = {.role = ARM_ROLE, .init_state = ARM_PROTECTED},
        .param =
        {
            .joint_count = ARM_JOINT_NUM,
            .use_differential = true,
            .end_to_tcp = ARM_END_TO_TCP,
            .dh =
            {
                [ARM_J0] = ARM_DH_J0,
                [ARM_J1] = ARM_DH_J1,
                [ARM_J2] = ARM_DH_J2,
                [ARM_J3] = ARM_DH_J3,
                [ARM_J4] = ARM_DH_J4,
                [ARM_J5] = ARM_DH_J5,
            },
            .zero_point =
            {
                [ARM_J0] = ARM_ZERO_J0,
                [ARM_J1] = ARM_ZERO_J1,
                [ARM_J2] = ARM_ZERO_J2,
                [ARM_J3] = ARM_ZERO_J3,
                [ARM_J4] = ARM_ZERO_J4,
                [ARM_J5] = ARM_ZERO_J5,
            },
            .direction =
            {
                [ARM_J0] = ARM_DIRECTION_J0,
                [ARM_J1] = ARM_DIRECTION_J1,
                [ARM_J2] = ARM_DIRECTION_J2,
                [ARM_J3] = ARM_DIRECTION_J3,
                [ARM_J4] = ARM_DIRECTION_J4,
                [ARM_J5] = ARM_DIRECTION_J5,
            },
            .limit =
            {
                [ARM_J0] = ARM_LIMIT_J0,
                [ARM_J1] = ARM_LIMIT_J1,
                [ARM_J2] = ARM_LIMIT_J2,
                [ARM_J3] = ARM_LIMIT_J3,
                [ARM_J4] = ARM_LIMIT_J4,
                [ARM_J5] = ARM_LIMIT_J5,
            },
            .gain =
            {
                [ARM_J0] = ARM_GAIN_J0,
                [ARM_J1] = ARM_GAIN_J1,
                [ARM_J2] = ARM_GAIN_J2,
                [ARM_J3] = ARM_GAIN_J3,
                [ARM_J4] = ARM_GAIN_J4,
                [ARM_J5] = ARM_GAIN_J5,
            },
            .speed_gain =
            {
                [ARM_J0] = ARM_SPD_GAIN_J0,
                [ARM_J1] = ARM_SPD_GAIN_J1,
                [ARM_J2] = ARM_SPD_GAIN_J2,
                [ARM_J3] = ARM_SPD_GAIN_J3,
                [ARM_J4] = ARM_SPD_GAIN_J4,
                [ARM_J5] = ARM_SPD_GAIN_J5,
            },
            .speed_target_dps = ARM_SPD_TARGET_DPS,
            .friction =
            {
                .enable = ARM_FRICTION_ENABLE,
                .joint_mask = ARM_FRICTION_JOINT_MASK,
                .coulomb_nm = ARM_FRICTION_COULOMB,
                .viscous_nm_per_dps = ARM_FRICTION_VISCOUS,
                .smooth_dps = ARM_FRICTION_SMOOTH_DPS,
                .speed_filter_alpha = ARM_FRICTION_SPEED_FILTER_ALPHA,
            },
            .gripper =
            {
                .grasp_torque_nm = ARM_GRIPPER_GRASP_TORQUE_NM,
                .hold_torque_nm = ARM_GRIPPER_HOLD_TORQUE_NM,
                .release_torque_nm = ARM_GRIPPER_RELEASE_TORQUE_NM,
                .stall_speed_dps = ARM_GRIPPER_STALL_SPEED_DPS,
                .range_min_deg = ARM_GRIPPER_RANGE_MIN_DEG,
                .range_max_deg = ARM_GRIPPER_RANGE_MAX_DEG,
                .stall_time_s = ARM_GRIPPER_STALL_TIME_S,
                .grasp_timeout_s = ARM_GRIPPER_GRASP_TIMEOUT_S,
                .cycle_s = ARM_CYCLE_S,
            },
            .force_test_torque_nm = ARM_FORCE_TEST_TORQUE_CFG_NM,
            .auto3 =
            {
                .radius_m = ARM_AUTO3_RADIUS_M,
                .rate_dps = ARM_AUTO3_RATE_DPS,
                .max_pos_err_m = ARM_AUTO3_MAX_POS_ERR_M,
            },
            .auto2 =
            {
                .center_x_m = ARM_AUTO2_CENTER_X_M,
                .center_z_m = ARM_AUTO2_CENTER_Z_M,
                .rate_dps = ARM_AUTO2_RATE_DPS,
                .max_pos_err_m = ARM_AUTO2_MAX_POS_ERR_M,
            },
            .auto1 =
            {
                .rate_mps = ARM_AUTO1_RATE_MPS,
                .sample_step_m = ARM_AUTO1_SAMPLE_STEP_M,
                .min_travel_m = ARM_AUTO1_MIN_TRAVEL_M,
                .max_pos_err_m = ARM_AUTO1_MAX_POS_ERR_M,
                .ff_force_n = ARM_AUTO1_FF_FORCE_CFG_N,
            },
            .gravity =
            {
                .enable = ARM_GRAVITY_ENABLE,
                .use_beta = ARM_GRAVITY_USE_BETA,
                .sign = ARM_GRAVITY_SIGN,
                .joint_mask = ARM_GRAVITY_JOINT_MASK,
                .g = ARM_GRAVITY_G,
                .pi = armGravityPi,
                .beta = armGravityBeta,
                .payload_mass_kg = ARM_GRAVITY_PAYLOAD_KG,
                .payload_com_m = ARM_GRAVITY_PAYLOAD_COM_M,
            },
            .ik =
            {
                .numeric =
                {
                    .damping = ARM_IK_DAMPING,
                    .orientation_length_m = ARM_IK_ORIENTATION_LENGTH_M,
                    .nullspace_gain = ARM_IK_NULLSPACE_GAIN,
                    .max_step_deg = ARM_IK_MAX_STEP_DEG,
                    .max_pos_err_m = ARM_IK_MAX_POS_ERR_M,
                    .max_rot_err_rad = ARM_IK_MAX_ROT_ERR_RAD,
                    .weight_floor = ARM_IK_WEIGHT_FLOOR,
                    .converged_pos_m = ARM_IK_CONVERGED_POS_M,
                    .converged_rot_rad = ARM_IK_CONVERGED_ROT_RAD,
                    .max_limit_passes = ARM_IK_MAX_LIMIT_PASSES,
                    .max_lead_deg = ARM_IK_MAX_LEAD_DEG,
                },
                .weight = ARM_IK_WEIGHT,
                .singular =
                {
                    .angle_deg = ARM_IK_SING_ANGLE_DEG,
                    .radius_m = ARM_IK_SING_RADIUS_M,
                },
                .type = ARM_IK_TYPE_NUMERIC,   /* 逆解策略：ARM_IK_TYPE_ANALYTIC 解析 / ARM_IK_TYPE_NUMERIC 数值；构型不支持解析时自动回落数值 */
            },
            .traj =
            {
                .duration_s = ARM_TRAJ_DURATION_S,
                .cycle_s = ARM_CYCLE_S,
                .end_abs_deg = ARM_TRAJ_END_ABS_DEG,
            },
        },
    };
    const bool armReady = Arm_Init(&armInstance, &config);

    configASSERT(armReady);
    (void)armReady;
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
