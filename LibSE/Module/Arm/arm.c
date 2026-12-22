#include "arm.h"

#include <math.h>
#include <string.h>

#include "algorism.h"

#include "arm_ik.h"
#include "arm_jointctrl.h"
#include "arm_kinematics.h"

/* 重力算法的静态工作区按 ARM_GRAVITY_MAX_DOF 开，必须不小于 Arm 的关节数上限 */
_Static_assert(ARM_GRAVITY_MAX_DOF >= ARM_MAX_JOINTS, "arm_dynamics.h 的工作区上限必须不小于 ARM_MAX_JOINTS");

#define ARM_STATE_BIT(state)    (1U << (state))
#define ARM_MASTER_STATE_MASK   (ARM_STATE_BIT(ARM_PROTECTED) | ARM_STATE_BIT(ARM_ENABLE) | \
                                 ARM_STATE_BIT(ARM_FEEDBACK) | ARM_STATE_BIT(ARM_MASTER) | \
                                 ARM_STATE_BIT(ARM_HOST) | ARM_STATE_BIT(ARM_IK) | \
                                 ARM_STATE_BIT(ARM_POS_TEST) | ARM_STATE_BIT(ARM_TRAJ) | \
                                 ARM_STATE_BIT(ARM_TRAJ_CART) | ARM_STATE_BIT(ARM_SPD_TEST) | \
                                 ARM_STATE_BIT(ARM_FORCE_TEST) | ARM_STATE_BIT(ARM_AUTO1) | \
                                 ARM_STATE_BIT(ARM_AUTO2) | ARM_STATE_BIT(ARM_AUTO3))
#define ARM_SERVANT_STATE_MASK  (ARM_STATE_BIT(ARM_PROTECTED) | ARM_STATE_BIT(ARM_ENABLE) | \
                                 ARM_STATE_BIT(ARM_AUTO) | ARM_STATE_BIT(ARM_SERVANT) | \
                                 ARM_STATE_BIT(ARM_HOST) | ARM_STATE_BIT(ARM_IK) | \
                                 ARM_STATE_BIT(ARM_POS_TEST) | ARM_STATE_BIT(ARM_TRAJ) | \
                                 ARM_STATE_BIT(ARM_TRAJ_CART) | ARM_STATE_BIT(ARM_SPD_TEST) | \
                                 ARM_STATE_BIT(ARM_FORCE_TEST) | ARM_STATE_BIT(ARM_AUTO1) | \
                                 ARM_STATE_BIT(ARM_AUTO2) | ARM_STATE_BIT(ARM_AUTO3))

/* 作用：判断目标状态是否属于当前角色的状态集（MASTER / SERVANT 各有一份白名单掩码）。
 * 调用：Arm_SetState 切换前校验时调用；只做查表，不修改任何状态。state 须为有效枚举值。 */
static bool Arm_StateAllowed(const Arm_t *arm, ArmState_t state)
{
    uint32_t mask = arm->config.state.role == ARM_ROLE_MASTER ? ARM_MASTER_STATE_MASK :
                                                                ARM_SERVANT_STATE_MASK;

    return (mask & ARM_STATE_BIT(state)) != 0U;
}

/* 作用：初始化七轴臂模块实例——校验配置 → 拷贝配置 → 预计算轨迹终点位姿 / 选 IK 类型 → 置首次对齐标志
 *       → 逐关节覆盖零点、绑定 CAN 反馈回调、初始化角度环/速度环 PID → 初始化夹爪状态。
 * 调用：Board_Init 的 Module_Init 里调用一次（module_init.c 的 Module_ArmInit），必须在 Comm_Start 打开
 *       CAN/UART 中断之前：Arm_Init 里的 Motor_BindCan 会登记 CAN 接收回调。
 *       返回 false 时 arm 已被 memset 成全 0（joint_count = 0），此后 Arm_Run 各循环空转、
 *       Arm_SetState 保持拒绝切换。不创建任务、不启动外设。 */
bool Arm_Init(Arm_t *arm, const ArmConfig_t *config)
{
    const uint8_t n = config->param.joint_count;

    memset(arm, 0, sizeof(*arm));
    /* 先校验再装配：失败时 arm 保持全 0，joint_count = 0，后续循环全部空转 */
    if (n < ARM_MIN_JOINTS || n > ARM_MAX_JOINTS)
    {
        return false;
    }
    if (!(config->param.traj.duration_s > 0.0f) || !(config->param.traj.cycle_s > 0.0f))
    {
        return false;   /* 也挡住 NaN */
    }
    for (uint8_t i = 0U; i < n; ++i)
    {
        if (config->motor.joint[i] == NULL)
        {
            return false;
        }
    }
    arm->config = *config;
    /* 理论目标位姿：测试终点关节角按 DH 表正解，存下来供调试观察，触发时直接用 */
    DH_ForwardKinematics(config->param.dh, config->param.traj.end_abs_deg, n,
                         arm->traj_cart.end_pose);
    Arm_EndPoseToTcp(arm, (const float (*)[4])arm->traj_cart.end_pose, arm->traj_cart.end_tcp_pose);
    arm->ik_topology = IkAnalytic_Detect(config->param.dh, n);
    arm->state = config->state.init_state;
    /* 先按配置选逆解类型；选了解析但当前构型没有解析解，回落到数值 */
    arm->ik_type = (config->param.ik.type == ARM_IK_TYPE_ANALYTIC &&
                    IkAnalytic_IsAvailable(arm->ik_topology)) ? ARM_IK_TYPE_ANALYTIC
                                                              : ARM_IK_TYPE_NUMERIC;
    /* 无论初始状态是不是使能态，第一次进使能都要先对齐目标、清 PID */
    arm->host.ctrl_align_pending = 1U;
    arm->host.host_align_pending = config->state.init_state == ARM_HOST ? 1U : 0U;
    arm->test.align_pending = config->state.init_state == ARM_POS_TEST ? 1U : 0U;
    arm->spd_test.align_pending = config->state.init_state == ARM_SPD_TEST ? 1U : 0U;
    arm->ik_rc.align_pending = config->state.init_state == ARM_IK ? 1U : 0U;
    arm->traj.align_pending = config->state.init_state == ARM_TRAJ ? 1U : 0U;
    arm->traj_cart.align_pending = config->state.init_state == ARM_TRAJ_CART ? 1U : 0U;

    for (uint8_t i = 0U; i < n; ++i)
    {
        Motor_t *motor = config->motor.joint[i];
        const ArmJointGain_t *gain = &config->param.gain[i];

        /* 零点以模块参数为准，覆盖电机初始化时的默认值 */
        motor->zero_point = config->param.zero_point[i];
        /* 反馈帧绑到各自的 CAN 实例，回调只把数据解析进电机对象 */
        (void)Motor_BindCan(motor, config->periph.can[i]);
        /* 增益没填的关节保持全 0，输出恒为 0，即使能后不动 */
        PIDInitialize(&arm->joint_ctrl[i].pid, gain->kp, gain->ki, gain->kd,
                      gain->d_alpha, gain->sum_error_max, gain->output_max);
        /* 每个关节各有一个速度环，只在 ARM_SPD_TEST 里用；增益没填就恒为 0 输出 */
        const ArmJointGain_t *sgain = &config->param.speed_gain[i];

        PIDInitialize(&arm->joint_ctrl[i].spd_pid, sgain->kp, sgain->ki, sgain->kd,
                      sgain->d_alpha, sgain->sum_error_max, sgain->output_max);
    }
    if (config->motor.tcp_motor != NULL &&
        config->periph.can[ARM_J6] != NULL)
    {
        (void)Motor_BindCan(config->motor.tcp_motor,
                            config->periph.can[ARM_J6]);
    }
    /* 夹爪参数取 arm.h 里的默认宏，初始松开；必须在 memset 之后 */
    Arm_GripperInit(arm);
    return true;
}

/*--------------------------------------状态机--------------------------------------*/
/* 作用：机械臂状态机唯一入口——校验角色是否允许目标状态；只有状态真的变化才做“进入新状态”的边沿动作：
 *       置各目标状态的 align_pending（下一周期 Arm_UpdateTarget 做首次对齐）、清上一状态残留
 *       （目标力、轨迹、host/IK 掩码、各模式小状态与 CH4 armed 标志），并在 PROTECTED 边沿
 *       各发一次失能 / 使能命令。
 * 调用：ArmTask 每 2ms 的 Arm_RcStateSync 按遥控拨杆组合调用（system_task.c），在 Arm_Run 之前：
 *       pending 标志当周期就会在 Arm_UpdateTarget 里被消费。重复传当前状态是幂等的（不做动作、返回 true）。
 * 返回：false = joint_count 为 0（Arm_Init 失败）或该状态不属于本机角色；true = 请求被接受。 */
bool Arm_SetState(Arm_t *arm, ArmState_t state)
{
    const ArmState_t previous_state = arm->state;

    if (arm->config.param.joint_count == 0U || !Arm_StateAllowed(arm, state))
    {
        return false;
    }

    if (state != arm->state)
    {
        arm->state = state;
        /* 进使能态不能沿用上一个状态的目标和积分，下个周期先对齐观测 */
        arm->host.ctrl_align_pending = 1U;
        arm->host.host_align_pending = state == ARM_HOST ? 1U : 0U;
        arm->test.align_pending = state == ARM_POS_TEST ? 1U : 0U;
        arm->ik_rc.align_pending = state == ARM_IK ? 1U : 0U;
        arm->spd_test.align_pending = state == ARM_SPD_TEST ? 1U : 0U;
        arm->force_test.align_pending = state == ARM_FORCE_TEST ? 1U : 0U;
        /* 只有重新进入 ARM_AUTO1 才清零重新初始化 core_x/z0/theta/r；AUTO2/AUTO3 入口沿用上一次的估计 */
        arm->auto_core.align_pending = state == ARM_AUTO1 ? 1U : 0U;
        if (state == ARM_AUTO1)
        {
            arm->auto_core.phi2_rad = 0.0f;
        }
        else if (previous_state == ARM_AUTO2 && arm->auto2.valid != 0U)
        {
            arm->auto_core.phi2_rad = arm->auto2.phi_rad;   /* 清零 auto2.phi_rad 之前先锁存，AUTO3 入口要用 */
        }
        arm->auto2.align_pending = state == ARM_AUTO2 ? 1U : 0U;
        arm->auto2.valid = 0U;
        arm->auto2.phi_rad = 0.0f;
        arm->auto3.align_pending = state == ARM_AUTO3 ? 1U : 0U;
        arm->auto3.valid = 0U;
        arm->auto3.phi_rad = 0.0f;
        arm->auto_gripper_armed = 0U;   /* 进入后 CH4 要先回到释放区才能触发夹爪 */
        arm->force_test.limit_blocked = 0U;
        arm->force_test.ch4_gripper_armed = 0U;     /* 进入后 CH4 要先回到释放区才能触发夹爪 */
        /* 每次状态切换都清掉 TCP 目标力，不把上一个状态的力带进新状态 */
        Arm_ExtForceClear(arm);
        if (state == ARM_SPD_TEST)
        {
            /* 进入后默认被测关节 J0；CH4 要先回到释放区才能切换 */
            arm->spd_test.selected_joint = 0U;
            arm->spd_test.ch4_switch_armed = 0U;
            arm->spd_test.speed_mask = 0U;
            arm->spd_test.hold_mask = 0U;
        }
        if (state == ARM_POS_TEST)
        {
            arm->test.selected_joint = 0U;
            /* Do not change joint until CH4 is released after entering this state. */
            arm->test.ch4_switch_armed = 0U;
            arm->test.ch4_gripper_armed = 0U;
        }
        if (state == ARM_IK)
        {
            arm->ik_rc.attitude_mode = 0U;
            arm->ik_rc.ch4_switch_armed = 0U;
        }
        /* 每次状态切换都丢弃正在执行的轨迹；进入后 CH4 必须先回到释放区才能触发 */
        arm->traj.align_pending = state == ARM_TRAJ ? 1U : 0U;
        arm->traj_cart.align_pending = state == ARM_TRAJ_CART ? 1U : 0U;
        arm->traj_cart.ch4_switch_armed = 0U;
        arm->traj_cart.running = 0U;
        arm->traj_cart.done = 0U;
        arm->traj_cart.reject = 0U;
        arm->traj_cart.t_s = 0.0f;
        arm->traj.ch4_switch_armed = 0U;
        arm->traj.running = 0U;
        arm->traj.done = 0U;
        arm->traj.reject_mask = 0U;
        arm->traj.t_s = 0.0f;

        /* HOST / IK 的每次进出都从零闭环、零有效目标开始，IK 活动状态一并退出 */
        arm->host.host_closed_loop_mask = 0U;
        arm->host.host_target_valid_mask = 0U;
        Arm_StopIk(arm);

        /* 从任何非保护状态切入保护时发一次失能；没有失能实现的电机跳过 */
        if (previous_state != ARM_PROTECTED && state == ARM_PROTECTED)
        {
            Arm_SendDisableCommand(arm);
        }
        else if (previous_state == ARM_PROTECTED && state != ARM_PROTECTED)
        {
            /* Run once on the protection-exit edge; never resend periodically. */
            Arm_SendEnableCommand(arm);
        }
    }
    return true;
}

/* 作用：记录遥控接收器是否在线到 arm->host.rc_online。该字段只用于 Host 状态帧的
 *       HOST_FLAG_RC_ONLINE 上报（host.c），本身不触发保护。
 * 调用：ArmTask 的 Arm_RcStateSync 每周期调用一次；掉线时由调用方另外 Arm_SetState(ARM_PROTECTED)。 */
void Arm_SetRcOnline(Arm_t *arm, bool online)
{
    if (arm != NULL)
    {
        arm->host.rc_online = online ? 1U : 0U;
    }
}

/* 作用：只给 CH1 / CH4 的测试用便捷封装，等价于 Arm_SetRcInput(arm, 0, ch1, 0, 0, ch4)——
 *       ch0/ch2/ch3 一并被清 0（其余状态会丢失这三路输入）。
 * 调用：当前工程没有调用者（保留给测试）；arm 为 NULL 时转调的 Arm_SetRcInput 会直接返回。 */
void Arm_SetTestInput(Arm_t *arm, int16_t ch1, int16_t ch4)
{
    Arm_SetRcInput(arm, 0, ch1, 0, 0, ch4);
}

/* 作用：把解码后的 DT7 五个通道缓存到各状态子结构自己的输入字段
 *       （test / spd_test / force_test / traj / traj_cart / ik_rc 各自的 ch*）；
 *       只存 int16_t 原值，不做死区/阈值（在各 Arm_UpdateXxxTarget 里判断），不做状态切换。
 * 调用：ArmTask 的 Arm_RcStateSync 每周期在 Arm_Run 之前调用；掉线或无有效帧时调用方传全 0。
 *       arm == NULL 直接返回；必须与 Arm_Run 同一任务上下文。 */
void Arm_SetRcInput(Arm_t *arm, int16_t ch0, int16_t ch1, int16_t ch2,
                    int16_t ch3, int16_t ch4)
{
    if (arm == NULL)
    {
        return;
    }

    arm->test.ch1 = ch1;
    arm->test.ch4 = ch4;
    arm->spd_test.ch1 = ch1;
    arm->spd_test.ch4 = ch4;
    arm->force_test.ch1 = ch1;
    arm->force_test.ch2 = ch2;
    arm->force_test.ch3 = ch3;
    arm->force_test.ch4 = ch4;
    arm->traj.ch4 = ch4;
    arm->traj_cart.ch4 = ch4;
    arm->ik_rc.ch0 = ch0;
    arm->ik_rc.ch1 = ch1;
    arm->ik_rc.ch2 = ch2;
    arm->ik_rc.ch3 = ch3;
    arm->ik_rc.ch4 = ch4;
}

/* 作用：HOST 模式的单关节目标接口（上位机 SET_HOST_TARGET 的落点）。
 *       - 校验 arm / 关节号 / 状态必须是 ARM_HOST / 目标必须是有限数；
 *       - 若 host_align_pending 还挂起（首次进入 HOST 尚未对齐）则先 Arm_AlignHostTarget 锁存限位并对齐；
 *       - multi_turn=true：target_deg 为多圈角，必须在锁存的多圈限位内；false：按单圈绝对角解释，
 *         换算到当前圈（observer.joint_deg + 单圈差）并截到锁存的多圈限位；
 *       - 更新 host_target_deg / valid_mask / closed_loop_mask，闭环状态变化时 PIDReset 该关节；
 *       - 调用 Arm_StopIk 退出逆解（单关节目标接管逆解输出）。
 * 返回：ARM_HOST_TARGET_OK / WRONG_STATE（非 ARM_HOST）/ BAD_TARGET（参数不合法）。
 * 调用：UartTransmitTask → Host_Step → Host_ProcessSetTarget（UART10 收到命令后在任务上下文执行）；
 *       与 Arm_Run 不在同一任务，注意写 ctrl->target_deg 等字段的跨任务时序。 */
ArmHostTargetResult_t Arm_SetHostTarget(Arm_t *arm, uint8_t joint, float target_deg,
                                        bool closed_loop, bool multi_turn)
{
    ArmJointCtrl_t *ctrl;
    uint8_t bit;
    bool was_closed_loop;

    if (arm == NULL || joint >= arm->config.param.joint_count)
    {
        return ARM_HOST_TARGET_BAD_TARGET;
    }
    if (arm->state != ARM_HOST)
    {
        return ARM_HOST_TARGET_WRONG_STATE;
    }

    if (!((target_deg - target_deg) == 0.0f))
    {
        return ARM_HOST_TARGET_BAD_TARGET;
    }

    /* A target may arrive before the first HOST control cycle. Latch this
     * entry's limits first, then apply the PC target instead of letting the
     * deferred alignment overwrite it on the next Arm_Run. */
    if (arm->host.host_align_pending != 0U)
    {
        Arm_AlignHostTarget(arm);
        arm->host.host_align_pending = 0U;
        arm->host.ctrl_align_pending = 0U;
    }

    ctrl = &arm->joint_ctrl[joint];
    if (multi_turn)
    {
        if (!(target_deg >= ctrl->limit_min_deg && target_deg <= ctrl->limit_max_deg))
        {
            return ARM_HOST_TARGET_BAD_TARGET;
        }
        ctrl->target_deg = target_deg;
    }
    else
    {
        const ArmJointLimit_t *limit = &arm->config.param.limit[joint];

        if (!(target_deg >= limit->min_deg && target_deg <= limit->max_deg))
        {
            return ARM_HOST_TARGET_BAD_TARGET;
        }
        const float delta_deg = target_deg - arm->observer.joint_abs_deg[joint];
        ctrl->target_deg = arm->observer.joint_deg[joint] + delta_deg;
        if (ctrl->target_deg < ctrl->limit_min_deg)
        {
            ctrl->target_deg = ctrl->limit_min_deg;
        }
        else if (ctrl->target_deg > ctrl->limit_max_deg)
        {
            ctrl->target_deg = ctrl->limit_max_deg;
        }
    }

    /* 显式的单关节目标接管：数值逆解会在下个周期覆盖它，所以先退出 */
    Arm_StopIk(arm);
    bit = (uint8_t)(1U << joint);
    was_closed_loop = (arm->host.host_closed_loop_mask & bit) != 0U;
    arm->host.host_target_deg[joint] = ctrl->target_deg;
    arm->host.host_target_valid_mask |= bit;
    if (closed_loop)
    {
        arm->host.host_closed_loop_mask |= bit;
    }
    else
    {
        arm->host.host_closed_loop_mask &= (uint8_t)~bit;
    }
    if (closed_loop != was_closed_loop)
    {
        PIDReset(&arm->joint_ctrl[joint].pid);
    }
    return ARM_HOST_TARGET_OK;
}

/* 作用：关闭 HOST 目标控制——清 host 闭环掩码、Arm_StopIk，清重力/摩擦/外力的上一周期指令，
 *       把各关节 output 清 0 并 PIDReset；host_target_deg / valid_mask 保留。
 * 注意：状态仍是 ARM_HOST。下一周期 Arm_Run 会按 enable 重新计算并叠加重力（以及开启的摩擦/外力），
 *       所以它不是零力矩；要真正卸力请切 ARM_PROTECTED。
 * 调用：Host_ProcessCommands（host.c）检测到上位机 HOST_LINK_TIMEOUT_MS(300ms) 无帧且已有闭环关节时调用；
 *       也可由上层在退出 HOST 控制时调用。 */
void Arm_StopHostControl(Arm_t *arm)
{
    if (arm == NULL)
    {
        return;
    }

    arm->host.host_closed_loop_mask = 0U;
    Arm_StopIk(arm);
    /* 只清上一周期已算好的前馈指令；Arm_Run 每周期都会重算，所以 HOST 下重力前馈会在下个周期恢复，
     * 要让它真正停掉靠切 ARM_PROTECTED（走零指令路径）或关闭 gravity.enable / 编译开关 */
    Arm_GravityClear(arm);
    Arm_FrictionClear(arm);
    Arm_ExtForceClear(arm);     /* 目标力一并清掉，退出 HOST 后不会带着旧的力指令 */
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        arm->joint_ctrl[i].output = 0.0f;
        PIDReset(&arm->joint_ctrl[i].pid);
    }
}

/*--------------------------------------重力补偿--------------------------------------*/
/* 作用：把重力前馈指令 gravity.torque_cmd 清零并把 output_active 清 0（只清指令，不动增益/模型）。
 * 调用：Arm_StopHostControl 停控时用；正常每周期 Arm_GravityUpdate 会重新算。 */
void Arm_GravityClear(Arm_t *arm)
{
    memset(arm->gravity.torque_cmd, 0, sizeof(arm->gravity.torque_cmd));
    arm->gravity.output_active = 0U;
}

/* 作用：每周期计算重力前馈。用本周期 observer.joint_deg 调 ArmDynamics_GravityModel 算
 *       原始 dU/dq 存 gravity.torque_model 并置 model_valid；夹爪 HELD 时叠加末端负载重力矩；
 *       再经 ArmDynamics_GravityCommand 乘 sign、按 joint_mask 屏蔽后写入 gravity.torque_cmd。
 *       只计算、不下发、不单独限幅（与 PID 相加后由控制层按 total_output_max 统一限幅）。
 * 调用：Arm_Run 每 2ms 在观测之后、控制之前无条件调用——必须晚于 Arm_UpdateJointAngle。 */
void Arm_GravityUpdate(Arm_t *arm)
{
    ArmGravityState_t *gravity = &arm->gravity;

    gravity->model_valid = ArmDynamics_GravityModel(&arm->config.param.gravity, arm->config.param.dh,
                                                    arm->config.param.joint_count, arm->observer.joint_deg,
                                                    gravity->torque_model) ? 1U : 0U;
    /* 夹爪夹住物体（HELD）时叠加末端负载重力矩；抓取中 / 松开不补偿，保护态夹爪会回到松开所以自动停掉 */
    if (gravity->model_valid != 0U && arm->gripper.state == ARM_GRIPPER_HELD)
    {
        ArmDynamics_GravityPayloadAdd(arm->config.param.dh, arm->config.param.joint_count, arm->observer.joint_deg,
                                      arm->config.param.gravity.payload_mass_kg,
                                      arm->config.param.gravity.payload_com_m,
                                      arm->config.param.gravity.g, gravity->torque_model);
    }
    gravity->output_active = 0U;
    /* 重力只做符号和有效性处理，不做单轴预限幅；PID 与重力相加后由控制层统一做总力矩限幅 */
    ArmDynamics_GravityCommand(gravity->torque_model, arm->config.param.joint_count, gravity->model_valid != 0U,
                               arm->config.param.gravity.sign, NULL,
                               arm->config.param.gravity.joint_mask, gravity->torque_cmd);
}

/*--------------------------------------TCP 目标力--------------------------------------*/
/* 作用：把整个 ext_force 状态 memset 为 0（wrench_tcp / enable / valid / status / torque_*），
 *       等于撤销 TCP 目标力并关闭前馈使能。
 * 调用：Arm_SetState 每次状态切换、Arm_StopHostControl、Arm_SetTcpWrench(NULL)，
 *       以及力测试 / AUTO1 在不可用时每周期清理。 */
void Arm_ExtForceClear(Arm_t *arm)
{
    memset(&arm->ext_force, 0, sizeof(arm->ext_force));
}

/* 作用：写 TCP 系六维目标力 wrench = [Fx Fy Fz Mx My Mz]（N / N·m，TCP 要对外界施加的力）
 *       到 ext_force.wrench_tcp 并置 enable=1。wrench_tcp == NULL 等同 Arm_ExtForceClear（撤销，返回 true）；
 *       任一分量非有限数（NaN/Inf）→ 返回 false 且不改动原目标。
 *       只写目标：力矩映射由下一周期 Arm_ExtForceUpdate 做，成功才置 valid。没有超时，需每周期刷新。
 * 调用：Arm_ForceTestUpdate（ARM_FORCE_TEST 按 CH1~CH3 每周期写 Mx/My/Mz）、
 *       arm_auto.c 的 ARM_AUTO1（推进时写沿 core_z 的推力，不推进写 0）。 */
bool Arm_SetTcpWrench(Arm_t *arm, const float wrench_tcp[TCP_FORCE_DIM])
{
    if (wrench_tcp == NULL)
    {
        Arm_ExtForceClear(arm);
        return true;
    }
    for (uint8_t i = 0U; i < TCP_FORCE_DIM; ++i)
    {
        if (!((wrench_tcp[i] - wrench_tcp[i]) == 0.0f))
        {
            return false;
        }
    }
    memcpy(arm->ext_force.wrench_tcp, wrench_tcp, sizeof(arm->ext_force.wrench_tcp));
    arm->ext_force.enable = 1U;
    return true;
}

/* 作用：每周期把 TCP 目标力映射成关节 / 电机力矩（τ = Jᵀ·w）。
 *       先清 torque_joint、torque_cmd、output_active、valid；enable=0 直接返回（status=OK）；
 *       调 ArmDynamics_ExtForceTorque（6 轴有实现，7 轴当前返回 TCP_FORCE_UNSUPPORTED → 不出力）
 *       写临时 tau；成功 → torque_joint 存关节空间结果，差速腕 TcpForce_DiffTorque 换算后写 torque_cmd，
 *       valid=1。映射失败 → 保持全 0 / valid=0，Arm_AddExtForce 就不会叠加。
 * 调用：Arm_Run 每 2ms 调用一次，位于 Arm_ForceTestUpdate / Arm_AutoGripperUpdate 之后、
 *       Arm_UpdateTarget / Arm_JointControl 之前（本周期刚写的 wrench 当周期映射）。 */
void Arm_ExtForceUpdate(Arm_t *arm)
{
    ArmExtForceState_t *ext = &arm->ext_force;
    const uint8_t n = arm->config.param.joint_count;
    float tau[ARM_MAX_JOINTS];

    memset(ext->torque_joint, 0, sizeof(ext->torque_joint));
    memset(ext->torque_cmd, 0, sizeof(ext->torque_cmd));
    ext->output_active = 0U;
    ext->valid = 0U;
    if (ext->enable == 0U)
    {
        ext->status = (uint8_t)TCP_FORCE_OK;
        return;
    }
    ext->status = (uint8_t)ArmDynamics_ExtForceTorque(arm->config.param.dh, n,
                                                      (const float (*)[4])arm->config.param.end_to_tcp,
                                                      arm->observer.joint_deg, ext->wrench_tcp, tau);
    if (ext->status != (uint8_t)TCP_FORCE_OK)
    {
        return;     /* 失败时 torque_cmd 保持 0 */
    }
    /* 不乘符号：TCP 系三个轴的正方向就是力矩的正方向，关节空间力矩正方向 = 关节角增大方向 */
    memcpy(ext->torque_joint, tau, (size_t)n * sizeof(float));
    /* 差速腕：J4 电机同时承担 J4 和 J5 的力矩，J5 电机只承担 J5 的；未开差速时什么都不做 */
    TcpForce_DiffTorque(tau, n, arm->config.param.use_differential, ARM_J4, ARM_J5);
    memcpy(ext->torque_cmd, tau, (size_t)n * sizeof(float));
    ext->valid = 1U;
}

/*--------------------------------------摩擦补偿--------------------------------------*/
/* 作用：把摩擦前馈 friction.torque_cmd 清零并清 output_active。
 * 调用：Arm_StopHostControl，以及 Arm_FrictionUpdate 每周期开头。 */
void Arm_FrictionClear(Arm_t *arm)
{
    memset(arm->friction.torque_cmd, 0, sizeof(arm->friction.torque_cmd));
    arm->friction.output_active = 0U;
}

/* 作用：每周期算摩擦前馈：对 joint_mask 打开的轴，用电机角速度 motor_omega_dps 算
 *       tau = coulomb_nm*SignSmooth(omega, smooth_dps) + viscous_nm_per_dps*omega（N·m）；
 *       每周期先清 0，enable==0 直接返回；结果非有限值的轴置 0。
 *       只计算，是否叠加看 ARM_FRICTION_OUTPUT 与 enable（Arm_AddFriction），总限幅在控制层。
 * 调用：Arm_Run 每 2ms 在观测之后、控制之前调用一次。 */
void Arm_FrictionUpdate(Arm_t *arm)
{
    const ArmFrictionParam_t *param = &arm->config.param.friction;
    ArmFrictionState_t *friction = &arm->friction;

    Arm_FrictionClear(arm);
    if (param->enable == 0U)
    {
        return;
    }
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        if (((param->joint_mask >> i) & 1U) == 0U)
        {
            continue;
        }
        const float omega = arm->observer.motor_omega_dps[i];
        const float tau = param->coulomb_nm[i] * SignSmooth(omega, param->smooth_dps[i]) +
                          param->viscous_nm_per_dps[i] * omega;

        /* 非有限值（速度反馈异常）不输出 */
        friction->torque_cmd[i] = ((tau - tau) == 0.0f) ? tau : 0.0f;
    }
}

/*--------------------------------------夹爪--------------------------------------*/
/* 作用：把夹爪运行状态清零并设为松开（ARM_GRIPPER_RELEASED）；参数取自 config.param.gripper。
 * 调用：Arm_Init 最后一步（在 memset 之后）。 */
void Arm_GripperInit(Arm_t *arm)
{
    /* 参数在 arm->config.param.gripper（module_init.c 配置），这里只清运行状态，初始松开 */
    memset(&arm->gripper, 0, sizeof(arm->gripper));
    arm->gripper.state = ARM_GRIPPER_RELEASED;
}

/* 作用：复位夹爪状态机：回 RELEASED，清 grasp/release 请求、in_range、各计数、torque_cmd。
 * 调用：Arm_GripperUpdate 在保护态 / 无夹爪电机 / cycle_s 未配置 / 无反馈 / 反馈非有限值时调用。 */
void Arm_GripperClear(Arm_t *arm)
{
    ArmGripper_t *gripper = &arm->gripper;

    gripper->state = ARM_GRIPPER_RELEASED;
    gripper->grasp_request = 0U;
    gripper->release_request = 0U;
    gripper->in_range = 0U;
    gripper->stall_cycles = 0U;
    gripper->lost_cycles = 0U;
    gripper->grasp_cycles = 0U;
    gripper->torque_cmd = 0.0f;
}

/* 作用：置抓取请求 gripper.grasp_request=1，由下一次 Arm_GripperUpdate 消费
 *       （仅当前 state == ARM_GRIPPER_RELEASED 时生效）。
 * 调用：AUTO1~3 的 Arm_AutoGripperUpdate 在 CH4 边沿调用，上层也可调用。 */
void Arm_GripperGrasp(Arm_t *arm)
{
    if (arm != NULL)
    {
        arm->gripper.grasp_request = 1U;
    }
}

/* 作用：置松开请求 gripper.release_request=1（优先于抓取请求，任何夹爪状态都生效），
 *       由下一次 Arm_GripperUpdate 消费。
 * 调用：Arm_AutoGripperUpdate 的 CH4 边沿切换等上层逻辑。 */
void Arm_GripperRelease(Arm_t *arm)
{
    if (arm != NULL)
    {
        arm->gripper.release_request = 1U;
    }
}

/* 作用：夹爪状态机，用 tcp_motor 反馈的角度/角速度在 RELEASED / GRASPING / HELD 之间迁移，
 *       每周期算出 gripper.torque_cmd（只算力矩；由发送层 Arm_SendGripperCommand 写进 tcp_motor）。
 *       - 保护态、无 tcp_motor、cycle_s<=0、反馈 NO_FEEDBACK/COMM_LOST、反馈非有限 → Arm_GripperClear 返回；
 *       - RELEASED：输出 -release_torque；收到 grasp 请求 → GRASPING；
 *       - GRASPING：+grasp_torque；区间内低速持续 stall_time → HELD（+hold_torque）；
 *                    区间外低速持续 stall_time，或超 grasp_timeout → RELEASED（-release_torque）；
 *       - HELD：+hold_torque；堵转条件丢失持续 stall_time → RELEASED。
 * 调用：Arm_Run 每 2ms 在控制之前调用一次（在 Arm_GravityUpdate 之后，重力负载用的是上一周期夹爪状态）。 */
void Arm_GripperUpdate(Arm_t *arm)
{
    ArmGripper_t *gripper = &arm->gripper;
    const ArmGripperParam_t *param = &arm->config.param.gripper;
    const Motor_t *motor = arm->config.motor.tcp_motor;

    /* 保护态 / 无夹爪电机 / 周期未配置 / 电机无反馈：回松开、零力矩，不残留请求和计数 */
    if (motor == NULL || !(param->cycle_s > 0.0f) || arm->state == ARM_PROTECTED || motor->feedback.status == MOTOR_NO_FEEDBACK ||
        motor->feedback.status == MOTOR_COMM_LOST)
    {
        Arm_GripperClear(arm);
        return;
    }

    gripper->angle_deg = motor->feedback.multi_angle_deg;
    gripper->omega_dps = motor->feedback.omega_rads * MOTOR_RAD_TO_DEG;
    /* 非有限值（反馈异常）按松开处理 */
    if (((gripper->angle_deg - gripper->angle_deg) != 0.0f) ||
        ((gripper->omega_dps - gripper->omega_dps) != 0.0f))
    {
        Arm_GripperClear(arm);
        return;
    }

    const bool in_range = gripper->angle_deg >= param->range_min_deg &&
                          gripper->angle_deg <= param->range_max_deg;
    const bool slow = fabsf(gripper->omega_dps) < param->stall_speed_dps;
    const uint32_t need_cycles = (uint32_t)(param->stall_time_s / param->cycle_s);
    const uint32_t timeout_cycles = (uint32_t)(param->grasp_timeout_s / param->cycle_s);

    gripper->in_range = in_range ? 1U : 0U;

    /* 松开请求优先于抓取请求 */
    if (gripper->release_request != 0U)
    {
        gripper->state = ARM_GRIPPER_RELEASED;
    }
    else if (gripper->grasp_request != 0U && gripper->state == ARM_GRIPPER_RELEASED)
    {
        gripper->state = ARM_GRIPPER_GRASPING;
        gripper->stall_cycles = 0U;
        gripper->lost_cycles = 0U;
        gripper->grasp_cycles = 0U;
    }
    gripper->grasp_request = 0U;
    gripper->release_request = 0U;

    switch (gripper->state)
    {
    case ARM_GRIPPER_GRASPING:
        gripper->grasp_cycles++;
        gripper->torque_cmd = param->grasp_torque_nm;
        gripper->stall_cycles = (in_range && slow) ? gripper->stall_cycles + 1U : 0U;
        /* 区间外堵转：夹到端点或卡死，不是合适的抓取 */
        gripper->lost_cycles = (!in_range && slow) ? gripper->lost_cycles + 1U : 0U;
        if (gripper->stall_cycles >= need_cycles)
        {
            gripper->state = ARM_GRIPPER_HELD;
            gripper->lost_cycles = 0U;
            gripper->torque_cmd = param->hold_torque_nm;
        }
        else if (gripper->lost_cycles >= need_cycles || gripper->grasp_cycles >= timeout_cycles)
        {
            gripper->state = ARM_GRIPPER_RELEASED;
            gripper->torque_cmd = -param->release_torque_nm;
        }
        break;

    case ARM_GRIPPER_HELD:
        gripper->torque_cmd = param->hold_torque_nm;
        /* 保持中堵转条件持续丢失（物体滑脱、夹爪被推开）：回松开 */
        gripper->lost_cycles = (in_range && slow) ? 0U : gripper->lost_cycles + 1U;
        if (gripper->lost_cycles >= need_cycles)
        {
            gripper->state = ARM_GRIPPER_RELEASED;
            gripper->torque_cmd = -param->release_torque_nm;
        }
        break;

    case ARM_GRIPPER_RELEASED:
    default:
        gripper->state = ARM_GRIPPER_RELEASED;
        gripper->torque_cmd = -param->release_torque_nm;
        break;
    }
}

/* 作用：七轴臂每周期运行入口——按固定顺序完成“观测 → 前馈计算 → 目标 → 控制与发送”。
 * 调用：ArmTask 的循环里每 2ms 调用一次，位于 Arm_RcStateSync 之后（system_task.c）：
 *       RcStateSync 先读遥控器并 Arm_SetState 切换状态，Arm_Run 紧接着用同样的状态执行。
 *       要求 arm 已由 Arm_Init 初始化；只在 ArmTask 一个任务上下文里调用（内部动力学算法有静态工作区，
 *       不可重入、不可在中断里调）。本函数不阻塞、不启动外设。
 *
 * 顺序不能随意调换，各步依赖关系：
 *   1) 观测：UpdateJointAngle 把电机反馈刷新成关节角/角速度 → ForwardKinematics 用新关节角算 DH 正解
 *      → ExtractPose 取 TCP 位置/欧拉角。后面所有前馈与目标都要用这一份最新观测。
 *   2) 前馈/辅助计算（只写 torque_cmd 和状态，不直接发指令）：
 *      GravityUpdate 依赖 joint_deg；FrictionUpdate 依赖 motor_omega_dps；
 *      ForceTestUpdate 先写 TCP 目标力，ExtForceUpdate 才能当周期把它映射成关节力矩；
 *      AutoGripperUpdate 先置夹爪请求；GripperUpdate 再消费请求并算夹爪力矩。
 *   3) 目标：Arm_UpdateTarget 按 arm->state 选目标来源（ENABLE/HOST/IK/POS_TEST/TRAJ/...），
 *      限速后写 joint_ctrl[].target_deg / target_cmd_deg。
 *   4) 控制与发送：Arm_JointControl 做角度环 PID + 重力/摩擦/外力前馈叠加 → 总限幅 →
 *      按电机控制模式写 motorcmd → motor->motorops.sendcommand() 把 CAN 帧压入发送队列
 *      （真正的总线发送在 CanTransmitTask 里）。 */
void Arm_Run(Arm_t *arm)
{
    /* ===== 1. 观测：用本周期电机反馈刷新关节角、速度、正运动学与 TCP 位姿 ===== */
    Arm_UpdateJointAngle(arm);   /* 反馈→joint_abs_deg/joint_deg/motor_deg、反馈超时判定、电机角速度、差速腕合成 */
    Arm_ForwardKinematics(arm);  /* DH 正解：end_to_base → 乘 end_to_tcp → tcp_to_base */
    Arm_ExtractPose(arm);        /* 从 tcp_to_base 提 TCP 位置 + 欧拉角到 observer */
    /* ===== 2. 前馈与辅助计算：都只算不改执行；是否叠加由控制层按各自开关/valid 决定 ===== */
    /* 重力矩依赖本周期刚更新的关节角，必须放在观测之后、控制之前；输出 gravity.torque_cmd，不单独限幅 */
    Arm_GravityUpdate(arm);
    /* 摩擦力矩依赖本周期的电机角速度 motor_omega_dps；输出 friction.torque_cmd */
    Arm_FrictionUpdate(arm);
    /* 仅 ARM_FORCE_TEST：由遥控 CH1~CH3 生成 TCP 目标力（写 wrench_tcp）；必须赶在下面的 ExtForceUpdate 之前 */
    Arm_ForceTestUpdate(arm);
    /* AUTO1~3：CH4 边沿触发夹爪抓/松（只置 request，由下面的 GripperUpdate 消费） */
    Arm_AutoGripperUpdate(arm);
    /* TCP 目标力→关节力矩：τ = Jᵀ·w，依赖本周期关节角；失败或 enable=0 时 valid=0，不叠加 */
    Arm_ExtForceUpdate(arm);
    /* 夹爪状态机：用 tcp_motor 反馈算夹爪力矩 gripper.torque_cmd；发送层 Arm_SendGripperCommand 才写进电机 */
    Arm_GripperUpdate(arm);

    /* ===== 3. 目标：按 arm->state 选择目标来源并做限速（实现见 arm_jointctrl.c） =====
     * ENABLE: 目标=当前观测; HOST: 上位机目标; IK: 遥控→IK; POS_TEST/SPD_TEST/FORCE_TEST/TRAJ/TRAJ_CART/AUTO1~3: 各自逻辑
     * 首次进入（align_pending）的周期在这里锁存多圈限位、对齐观测、清 PID */
    Arm_UpdateTarget(arm);
    /* ===== 4. 控制与发送：角度环 PID + 重力/摩擦/外力前馈叠加 → total_output_max 总限幅
     * → Arm_WriteJointCommand 按电机模式写 motorcmd → motorops.sendcommand() 入 CAN 发送队列 ===== */
    Arm_JointControl(arm);
}
