#include "module_init.h"

#include "system_define.h"
#include "system_instance.h"

//每个模块的配置按外设、通信、电机、状态、参数五层写,没有就不写
/*--------------------------------------监控--------------------------------------*/
/* Order must match SystemTaskId_t; Monitor_Init fills each .heartbeat token */
static const MonitorTaskConfig_t monitorTasks[SYSTEM_TASK_COUNT] =
{
    [SYSTEM_TASK_CAN_TRANSMIT] = {
        .name = "CAN TX",
        .task_handle = &CanTransmitTaskHandle,
        .period_ms = TASK_CAN_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_CAN_TX_TIMEOUT_MS,
        .on_event = NULL,
        .context = NULL,
        .heartbeat = &can_tx_heartbeat,
    },
    [SYSTEM_TASK_UART_TRANSMIT] = {
        .name = "UART TX",
        .task_handle = &UartTransmitTaskHandle,
        .period_ms = TASK_UART_TRANSMIT_PERIOD_MS,
        .timeout_ms = MONITOR_UART_TX_TIMEOUT_MS,
        .on_event = NULL,
        .context = NULL,
        .heartbeat = &uart_tx_heartbeat,
    },
    [SYSTEM_TASK_ARM] = {
        .name = "Arm",
        .task_handle = &ArmTaskHandle,
        .period_ms = TASK_ARM_PERIOD_MS,
        .timeout_ms = MONITOR_ARM_TIMEOUT_MS,
        .on_event = NULL,
        .context = NULL,
        .heartbeat = &arm_heartbeat,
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
            .task_count = SYSTEM_TASK_COUNT,
            .tasks = monitorTasks,
        },
    };
    configASSERT(Monitor_Init(&systemMonitor, &config) == pdPASS);
}

/*--------------------------------------七轴臂--------------------------------------*/
//关节数，Arm_Init 校验范围 6~7。改成 6 时要同步：删掉 J6 的 DH/零点/方向/限位/增益/电机/CAN 配置，
//换成六轴的重力参数表（pi 24 维、beta 10 维）和 IK 权重（6 个）
#define ARM_JOINT_NUM                 7U
//自定义控制器，做主机
#define ARM_ROLE                      ARM_ROLE_MASTER
//改进DH参数表
#define ARM_DH_J0                     {0.0f, 0.0f, 0.0626f, 0.0f}
#define ARM_DH_J1                     {90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J2                     {90.0f, 0.0f, -0.148f, 0.0f}
#define ARM_DH_J3                     {90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J4                     {90.0f, 0.0f, 0.1f, 0.0f}
#define ARM_DH_J5                     {90.0f, 0.0f, 0.0f, 0.0f}
#define ARM_DH_J6                     {90.0f, 0.0f, 0.0f, 0.0f}
//DH 末端 -> TCP。TCP 原点位于 W 点沿末端 z 轴反向 0.045 m；
//x 轴取末端 z 轴，y 轴取 J5 零位方向（末端 y 轴），z 轴由右手系 X×Y 确定
#define ARM_END_TO_TCP                \
    {                                 \
        {0.0f, 0.0f, -1.0f, 0.0f},    \
        {0.0f, 1.0f, 0.0f, 0.0f},     \
        {1.0f, 0.0f, 0.0f, -0.045f},  \
        {0.0f, 0.0f, 0.0f, 1.0f},     \
    }
//根据你定义的坐标系的编码器零点，默认为x轴朝向一致的编码器值
#define ARM_ZERO_J0                   4108U
#define ARM_ZERO_J1                   19268U
#define ARM_ZERO_J2                   6740U
#define ARM_ZERO_J3                   21635U
#define ARM_ZERO_J4                   36500U    // J4/J6 对调后重新标定（2026-11-01）
#define ARM_ZERO_J5                   32676U
#define ARM_ZERO_J6                   52365U    // J4/J6 对调后重新标定（2026-11-01）
//关节 +q 方向相对编码器计数方向的符号：+1 正向转编码器增大
//只影响观测角的正负
#define ARM_DIRECTION_J0              1
#define ARM_DIRECTION_J1              1
#define ARM_DIRECTION_J2              (-1)
#define ARM_DIRECTION_J3              1
#define ARM_DIRECTION_J4              1         // 对调后沿用原 J4 关节的方向，实机未复核
#define ARM_DIRECTION_J5              1
#define ARM_DIRECTION_J6              (-1)      // 对调后沿用原 J6 关节的方向，实机未复核
//关节工作区间
#define ARM_LIMIT_J0                  {(-90.0f), 90.0f, 90.0f}
#define ARM_LIMIT_J1                  {(-20.0f), 175.0f, 90.0f}
// 原来：{(-175.0f), 175.0f, 60.0f}
#define LOCK_DEG                      -0.439453125f//J2的位置，到时候上电读一下填在这，
#define ARM_LIMIT_J2   {(LOCK_DEG - 0.5f), (LOCK_DEG + 0.5f), 60.0f}   // 锁死J2在一个角度
//#define ARM_LIMIT_J2                  {(-175.0f), 175.0f, 60.0f}
#define ARM_LIMIT_J3                  {(-110.0f), 110.0f, 90.0f}
#define ARM_LIMIT_J4                  {(-175.0f), 175.0f, 180.0f}
#define ARM_LIMIT_J5                  {(-120.0f), 70.0f, 210.0f}
#define ARM_LIMIT_J6                  {(-175.0f), 175.0f, 180.0f}
//关节速度限制 待加

//关节 PID 参数，单位 deg -> N*m，阻抗用PD
//每行：kp, ki, kd, d_alpha, sum_error_max, output_max, total_output_max，单位 deg -> N*m
#define ARM_GAIN_J0                   {0.1f, 0.0f, 1.2f, 0.80f, 0.0f, 1.2f, 1.2f}
#define ARM_GAIN_J1                   {0.4f, 0.0f, 5.0f, 0.80f, 0.0f, 2.5f, 2.5f}
// 给六轴自定义控制器用的J2
//#define ARM_GAIN_J2   {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}   // 这一套让电机失能，结构把固定件打出来以后再考虑
#define ARM_GAIN_J2                   {0.06f, 0.0f, 0.5f, 0.90f, 0.0f, 0.5f, 0.5f}
#define ARM_GAIN_J3                   {0.2f, 0.0f, 3.0f, 0.0f, 0.0f, 0.6f, 0.6f}
#define ARM_GAIN_J4                   {0.010f, 0.0f, 0.1f, 0.0f, 0.0f, 0.25f, 0.25f}
#define ARM_GAIN_J5                   {0.007f, 0.0f, 0.1f, 0.0f, 0.0f, 0.2f, 0.2f}
#define ARM_GAIN_J6                   {0.003f, 0.0f, 0.012f, 0.0f, 0.0f, 0.05f, 0.05f}

//重力补偿
#define ARM_GRAVITY_ENABLE            1U        //0：不计算，也不会有任何前馈
#define ARM_GRAVITY_USE_REFIT         1U        // 1：2026-12-26 固定 J2 重新拟合；0：恢复 2026-11-26 原参数
#define ARM_GRAVITY_USE_BETA          1U        //1：用 12 维 beta（正式控制）；0：用 28 维 pi（核对用）
//前馈符号相对 dU/dq：+1 同号；若实测悬停时关节往重力方向塌，把它改成 -1（只在 Arm_GravityUpdate 里乘一次）
#define ARM_GRAVITY_SIGN              1
#define ARM_GRAVITY_G                 9.81f
//各轴单独开关：1 = 该轴叠加重力前馈
#define ARM_GRAVITY_EN_J0             0U //六轴自定义控制器用0 7轴时改为1
#define ARM_GRAVITY_EN_J1             1U
#define ARM_GRAVITY_EN_J2             1U //让j2自己抱死
#define ARM_GRAVITY_EN_J3             1U
#define ARM_GRAVITY_EN_J4             1U
#define ARM_GRAVITY_EN_J5             1U        // 恢复 J5 重力前馈。单轴开关独立于参数组，回退参数时仍生效。
#define ARM_GRAVITY_EN_J6             1U
#define ARM_GRAVITY_JOINT_MASK        ((ARM_GRAVITY_EN_J0 << 0) | (ARM_GRAVITY_EN_J1 << 1) | (ARM_GRAVITY_EN_J2 << 2) | \
                                       (ARM_GRAVITY_EN_J3 << 3) | (ARM_GRAVITY_EN_J4 << 4) | (ARM_GRAVITY_EN_J5 << 5) | \
                                       (ARM_GRAVITY_EN_J6 << 6))

// 两组均按同一套七轴 DH 定义。切换 ARM_GRAVITY_USE_REFIT 后重新编译，pi 和 beta 成对切换。
// ARM_GRAVITY_USE_BETA 只选择同一组内的计算方式。pi 每行依次为 [m*cx, m*cy, m*cz, m]。
#if ARM_GRAVITY_USE_REFIT
// 2026-12-26：gravity_round1_187.csv + gravity_round2_81.csv，共 268 个静态候选点。
// 来源：Host/logs/gravity/gravity_fit.json。按实测力矩噪声加权，sign=+1，rcond=0.01，无零偏项。
// J2 固定在 LOCK_DEG 附近，拟合有效秩 11。改变 J2 锁定角或恢复七轴活动后需重新辨识。
// J1 额外倍率保持 1.0，避免重复补偿。以下为离线拟合结果，尚未通过实机悬停验证。
static const float armGravityPi[ARM_GRAVITY_PI_DIM_OF(ARM_JOINT_NUM)] =
{
    +0.0000000000f, +0.0000000000f, +0.0000000000f, +0.0000000000f,  // J0
    -0.0109122088f, +0.0815282671f, +0.0000000000f, +0.0000000000f,  // J1
    -0.0109092222f, -0.0004351996f, -0.0815282671f, +0.0120661835f,  // J2
    -0.0034038748f, -0.0141060638f, +0.0004351996f, +0.0120661835f,  // J3
    -0.0007607872f, -0.0000984309f, +0.0141060638f, +0.0134767899f,  // J4
    +0.0004384027f, +0.0025928181f, +0.0000984309f, +0.0134767899f,  // J5
    -0.0000871672f, +0.0000904339f, -0.0025928181f, +0.0134767899f,  // J6
};

// 由上面的 28 维 pi 投影得到 12 维 beta，按 h2 到 h7 的 x、y 分量排列。
static const float armGravityBeta[ARM_GRAVITY_BETA_DIM_OF(ARM_JOINT_NUM)] =
{
    -0.0109122088f, +0.1726118192f,  // h2x, h2y
    -0.0109092222f, -0.0008703991f,  // h3x, h3y
    -0.0034038748f, -0.0322551645f,  // h4x, h4y
    -0.0007607872f, -0.0001968618f,  // h5x, h5y
    +0.0004384027f, +0.0051856362f,  // h6x, h6y
    -0.0000871672f, +0.0000904339f,  // h7x, h7y
};
#else
// 2026-11-26 原始参数，保留用于对照和回退。
//28 维 pi
static const float armGravityPi[ARM_GRAVITY_PI_DIM_OF(ARM_JOINT_NUM)] =
{
    +0.0000000000f, +0.0000000000f, +0.0000000000f, +0.0000000000f,  //link0 (J0)
    -0.0004752478f, +0.0819734718f, +0.0000000000f, +0.0000000000f,  //link1 (J1)
    -0.0054564876f, +0.0000241475f, -0.0819734718f, +0.0121320738f,  //link2 (J2)
    +0.0006196353f, -0.0130415714f, -0.0000241475f, +0.0121320738f,  //link3 (J3)
    -0.0003754912f, +0.0002746489f, +0.0130415714f, +0.0134362310f,  //link4 (J4)
    +0.0004932583f, +0.0030319493f, -0.0002746489f, +0.0134362310f,  //link5 (J5)
    -0.0001107794f, +0.0001979887f, -0.0030319493f, +0.0134362310f,  //link6 (J6)
};
//12 维基参数 beta = [h2x h2y h3x h3y h4x h4y h5x h5y h6x h6y h7x h7y]
//来源：gravity_20261126_210025.csv，按上方嵌入式 DH 和保存的逐关节噪声做加权拟合后投影
static const float armGravityBeta[ARM_GRAVITY_BETA_DIM_OF(ARM_JOINT_NUM)] =
{
    -0.0004752478f, +0.1735037239f,  //h2x, h2y
    -0.0054564876f, +0.0000482951f,  //h3x, h3y
    +0.0006196353f, -0.0301140122f,  //h4x, h4y
    -0.0003754912f, +0.0005492978f,  //h5x, h5y
    +0.0004932583f, +0.0060638986f,  //h6x, h6y
    -0.0001107794f, +0.0001979887f,  //h7x, h7y
};
#endif  // ARM_GRAVITY_USE_REFIT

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
#define ARM_IK_MAX_LEAD_DEG           1000.0      //指令领先实测角的上限，why这个意思是就是慢慢跟防止跳变？，直接算呢
//#define ARM_IK_WEIGHT                 {1.0f, 1.0f, 1.0f, 1.0f, 0.5f, 0.5f, 0.5f}  //关节权重，越大越不愿动
#define ARM_IK_WEIGHT        {1.0f, 1.0f, 1000.0f, 1.0f, 0.5f, 0.5f, 0.5f}//改大J2让J2不动，六轴自定义控制器用

//ARM_TRAJ：总耗时 T（秒，所有关节共用，峰值速度 = 1.5 * 该关节位移 / T）和更新周期（必须与 Arm 任务周期一致，当前 2 ms）
#define ARM_TRAJ_DURATION_S           2.0f
#define ARM_TRAJ_CYCLE_S              0.002f
//ARM_TRAJ 最大角速度由 ARM_LIMIT_J0..J6 的 max_vel_dps 配置。
//ARM_TRAJ / ARM_TRAJ_CART 的测试终点，J0..J6 顺序，单位 deg，按单圈绝对角解释；笛卡尔终点位姿由它按 DH 表正解得到
//#define ARM_TRAJ_END_ABS_DEG          {7.251f, 27.411f, 4.395f, -102.015f, 3.241f, 49.790f, 55.558f}
#define ARM_TRAJ_END_ABS_DEG          {7.251f, 27.411f, LOCK_DEG, -102.015f, 3.241f, 49.790f, 55.558f}//锁死J2在一个角度

//J0~J3 在 CAN1，J4~J6 在 CAN2，反馈在 Arm_Init 里绑到对应 CAN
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
                [ARM_J0] = can1,
                [ARM_J1] = can1,
                [ARM_J2] = can1,
                [ARM_J3] = can1,
                [ARM_J4] = can2,
                [ARM_J5] = can2,
                [ARM_J6] = can2,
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
                [ARM_J6] = &armJ6Motor.base,
            },
        },
        .state = {.role = ARM_ROLE, .init_state = ARM_PROTECTED},
        .param =
        {
            .joint_count = ARM_JOINT_NUM,
            .end_to_tcp = ARM_END_TO_TCP,
            .dh =
            {
                [ARM_J0] = ARM_DH_J0,
                [ARM_J1] = ARM_DH_J1,
                [ARM_J2] = ARM_DH_J2,
                [ARM_J3] = ARM_DH_J3,
                [ARM_J4] = ARM_DH_J4,
                [ARM_J5] = ARM_DH_J5,
                [ARM_J6] = ARM_DH_J6,
            },
            .zero_point =
            {
                [ARM_J0] = ARM_ZERO_J0,
                [ARM_J1] = ARM_ZERO_J1,
                [ARM_J2] = ARM_ZERO_J2,
                [ARM_J3] = ARM_ZERO_J3,
                [ARM_J4] = ARM_ZERO_J4,
                [ARM_J5] = ARM_ZERO_J5,
                [ARM_J6] = ARM_ZERO_J6,
            },
            .direction =
            {
                [ARM_J0] = ARM_DIRECTION_J0,
                [ARM_J1] = ARM_DIRECTION_J1,
                [ARM_J2] = ARM_DIRECTION_J2,
                [ARM_J3] = ARM_DIRECTION_J3,
                [ARM_J4] = ARM_DIRECTION_J4,
                [ARM_J5] = ARM_DIRECTION_J5,
                [ARM_J6] = ARM_DIRECTION_J6,
            },
            .limit =
            {
                [ARM_J0] = ARM_LIMIT_J0,
                [ARM_J1] = ARM_LIMIT_J1,
                [ARM_J2] = ARM_LIMIT_J2,
                [ARM_J3] = ARM_LIMIT_J3,
                [ARM_J4] = ARM_LIMIT_J4,
                [ARM_J5] = ARM_LIMIT_J5,
                [ARM_J6] = ARM_LIMIT_J6,
            },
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
            .gravity =
            {
                .enable = ARM_GRAVITY_ENABLE,
                .use_beta = ARM_GRAVITY_USE_BETA,
                .sign = ARM_GRAVITY_SIGN,
                .joint_mask = ARM_GRAVITY_JOINT_MASK,
                .g = ARM_GRAVITY_G,
                .pi = armGravityPi,
                .beta = armGravityBeta,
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
            },
            .traj =
            {
                .duration_s = ARM_TRAJ_DURATION_S,
                .cycle_s = ARM_TRAJ_CYCLE_S,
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
void Module_Init(void)
{
    Module_MonitorInit();
    Module_ArmInit();
    Module_HostInit();
}
