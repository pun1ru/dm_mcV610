#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"
#include "robot_mapping.h"
#ifndef ROBOT_HOST_TEST
#include "system_instance.h"
#include "bsp_timer.h"
#include <math.h>
#include "task.h"

/* 两组实际角均按 20 Hz 回传；分帧到达时保留上一组的有效期。 */
static void UpdateBoardTargets(Robot_t *robot)
{
    RobotOutput_t *out = &robot->output;
    const B2BRole_t peer = b2bInstance.active_peer;
    const uint32_t now = BSP_Timer_GetTickMs();
    const bool enabled = robot->state.mode == ROBOT_ENABLED && robot->state.remote_online;
    const bool capture = !enabled || out->hold_state != robot->state.current_state ||
                         now - out->feedback_ms > b2bInstance.config.param.peer_timeout_ms;
    const bool was_arm = out->arm_valid;
    const bool was_gimbal = out->gimbal_valid;
    out->arm_valid = out->gimbal_valid = false;
    if (!enabled) out->hold_state = RS_UNKNOWN;
    if (peer != B2B_ROLE_ARM && peer != B2B_ROLE_GIMBAL) return;

    const B2BData_t *rx = B2B_Rx(&b2bInstance, peer);
    if (!rx || rx->state.state > B2B_STATE_ENABLE) return;
    const uint8_t slots = b2bInstance.peer_slots;
    const uint32_t *stamp = b2bInstance.rx_slot_last_ms[peer];
    const uint32_t timeout = b2bInstance.config.param.peer_timeout_ms;
    if (!(slots & (1U << 1)) || now - stamp[1] > timeout) return;
    if (peer == B2B_ROLE_ARM) {
        if (!(slots & (1U << 2)) || now - stamp[2] > timeout) return;
        const uint32_t age1 = now - stamp[1], age2 = now - stamp[2];
        if ((age1 > age2 ? age1 - age2 : age2 - age1) > 10U) {
            out->arm_valid = was_arm && !capture;
            return;
        }
        if (capture || !was_arm) {
            for (unsigned i = 0; i < B2B_ARM_JOINT_COUNT; ++i)
                out->joint_deg[i] = B2B_CdegToDeg(rx->arm_actual.joint_cdeg[i]);
        }
        out->feedback_ms = age1 > age2 ? stamp[1] : stamp[2];
        out->arm_valid = true;
    } else {
        if (!isfinite(rx->gimbal_actual.yaw_deg) || !isfinite(rx->gimbal_actual.pitch_deg)) return;
        if (capture || !was_gimbal) {
            out->yaw_deg = rx->gimbal_actual.yaw_deg;
            out->pitch_deg = rx->gimbal_actual.pitch_deg;
        }
        out->feedback_ms = stamp[1];
        out->gimbal_valid = true;
    }
    if (enabled) out->hold_state = robot->state.current_state;
}
#endif

void Robot_Init(Robot_t *robot)
{
    *robot = (Robot_t){0};
    QHsm_ctor(&robot->sm.super, Q_STATE_CAST(&RobotModel_initial));//Qhsm构造函数
    QASM_INIT(&robot->sm, NULL, 0U);//启动 state machine
    RobotState_Update(&robot->state, &robot->sm, Q_EMPTY_SIG, REMOTE_NONE, &robot->feedback);
    robot->output.chassis = RobotAdapter_ChassisInput(robot);
}

/* 仅由 RobotTask 分发事件，禁止从接收中断直接调用。 */
void Robot_Run(Robot_t *robot)
{
    const RemoteInput_t previous = robot->input.remote;
    RobotInput_Update(&robot->input);
    RobotAdapter_ReadFeedback(&robot->feedback);
    const QSignal sig = RobotMapping_Read(&robot->input, &previous, &robot->sm);
    if (sig != Q_EMPTY_SIG) {
        QEvt const event = QEVT_INITIALIZER(sig);
        QASM_DISPATCH(&robot->sm, &event, 0U);
    }
    RobotState_Update(&robot->state, &robot->sm, sig, robot->input.remote.source, &robot->feedback);
    robot->output.chassis = RobotAdapter_ChassisInput(robot);
#ifndef ROBOT_HOST_TEST
    UpdateBoardTargets(robot);
#endif
}

#ifndef ROBOT_HOST_TEST
// Wire units: centidegrees, J0..J5; J6 is unused (not the gripper).
static const B2BArmAngles_t armStair2 = {{-8587, -16500, -8500, 459, 785, -75, 0}};
static const B2BArmAngles_t armTravel = {{-88, -17001, 7044, -177, 4096, 3222, 0}};

static void PublishBoard(const Robot_t *robot)
{
    const RobotOutput_t *out = &robot->output;
    B2BData_t tx = {.timestamp_ms = BSP_Timer_GetTickMs()};
    const bool enabled = robot->state.mode == ROBOT_ENABLED && robot->state.remote_online;
    const RobotEquipment_t peer = robot->feedback.equipment;
    if (enabled && peer == EQUIP_GIMBAL && out->gimbal_valid) {
        tx.gimbal_state.state = B2B_STATE_ENABLE;
        tx.gimbal_state.substate = B2B_GIMBAL_SUB_NORMAL;
        tx.gimbal_target = (B2BAngle_t){out->yaw_deg, out->pitch_deg};
    }
    if (enabled && peer == EQUIP_ARM && out->arm_valid) {
        tx.arm_state.state = B2B_STATE_ENABLE;
        switch (robot->state.current_state) {
        case RS_FOLLOW:
            tx.arm_state.state = B2B_STATE_PROTECT;
            tx.arm_state.flags = B2B_ARM_FLAG_FOLLOW;
            break;
        case RS_STAIR1: tx.arm_state.flags = B2B_ARM_FLAG_STAIR1; break;
        case RS_STAIR2: tx.arm_state.flags = B2B_ARM_FLAG_STAIR2; break;
        case RS_STAIR3: tx.arm_state.flags = B2B_ARM_FLAG_STAIR3; break;
        case RS_SERVANT:  tx.arm_state.substate = B2B_ARM_SUB_SERVANT; break;
        case RS_PLANNING: tx.arm_state.substate = B2B_ARM_SUB_PLANNING; break;
        case RS_FEEDBACK: tx.arm_state.substate = B2B_ARM_SUB_FEEDBACK; break;
        case RS_IK:       tx.arm_state.substate = B2B_ARM_SUB_IK; break;
        case RS_AUTO1:    tx.arm_state.substate = B2B_ARM_SUB_AUTO1; break;
        case RS_AUTO2:    tx.arm_state.substate = B2B_ARM_SUB_AUTO2; break;
        case RS_AUTO3:    tx.arm_state.substate = B2B_ARM_SUB_AUTO3; break;
        case RS_MASTER:  /* QM 的 Free 默认进入 master 叶子状态 */
        case RS_FREE:     tx.arm_state.substate = B2B_ARM_SUB_FREE; break;
        default:          tx.arm_state.state = B2B_STATE_PROTECT; break;
        }
        if (tx.arm_state.flags & B2B_ARM_POSE_MASK) {
            tx.arm_state.substate = B2B_ARM_SUB_STAIR;
            if (tx.arm_state.state == B2B_STATE_ENABLE)
                tx.arm_targets = (tx.arm_state.flags & B2B_ARM_FLAG_STAIR2) ? armStair2 : armTravel;
        } else {
            for (unsigned i = 0; i < B2B_ARM_JOINT_COUNT; ++i)
                tx.arm_targets.joint_cdeg[i] = B2B_DegToCdeg(out->joint_deg[i]);
        }
    }
    /* 裁判数据由 UART 中断更新，英雄使用 42 mm 枪管。 */
    taskENTER_CRITICAL();
    tx.referee.heat_limit = ext_game_robot_status.shooter_barrel_heat_limit;
    tx.referee.heat = ext_power_heat_data.shooter_42mm_barrel_heat;
    const float speed = ext_shoot_data.initial_speed;
    taskEXIT_CRITICAL();
    if (speed > 0.0f && speed < 655.35f)
        tx.referee.bullet_speed_cm_s = (uint16_t)(speed * 100.0f + 0.5f);
    tx.referee.seq = (uint16_t)b2bInstance.tx_count[0][0];
    B2B_Input(&b2bInstance, &tx);
}
#endif

void Robot_Publish(const Robot_t *robot)
{
#ifndef ROBOT_HOST_TEST
    const RobotChassisMail_t mail = {
        .cmd = robot->output.chassis,
        .publish_tick = xTaskGetTickCount(),
    };
    (void)xQueueOverwrite(robotChassisQueue, &mail);
    PublishBoard(robot);
#else
    (void)robot;
#endif
}
