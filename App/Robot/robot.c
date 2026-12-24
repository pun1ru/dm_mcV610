#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"
#include "robot_mapping.h"
#ifndef ROBOT_HOST_TEST
#include "system_instance.h"
#include "bsp_timer.h"
#include "task.h"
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
}

#ifndef ROBOT_HOST_TEST
static void PublishBoard(const Robot_t *robot)
{
    const RobotOutput_t *out = &robot->output;
    B2BData_t tx = {.timestamp_ms = BSP_Timer_GetTickMs()};
    const bool enabled = robot->state.mode == ROBOT_ENABLED && robot->state.remote_online;
    const RobotEquipment_t peer = robot->feedback.equipment;
    if (enabled && peer == EQUIP_GIMBAL && out->gimbal_valid) {
        tx.state.state = B2B_STATE_ENABLE;
        tx.state.substate = B2B_GIMBAL_SUB_NORMAL;
        tx.gimbal_target = (B2BAngle_t){out->yaw_deg, out->pitch_deg};
    }
    if (enabled && peer == EQUIP_ARM && out->arm_valid) {
        tx.arm_state.state = B2B_STATE_ENABLE;
        switch (robot->state.current_state) {
        case RS_SERVANT:  tx.arm_state.substate = B2B_ARM_SUB_SERVANT; break;
        case RS_PLANNING: tx.arm_state.substate = B2B_ARM_SUB_PLANNING; break;
        case RS_FEEDBACK: tx.arm_state.substate = B2B_ARM_SUB_FEEDBACK; break;
        case RS_AUTO1:    tx.arm_state.substate = B2B_ARM_SUB_AUTO1; break;
        case RS_AUTO2:    tx.arm_state.substate = B2B_ARM_SUB_AUTO2; break;
        case RS_AUTO3:    tx.arm_state.substate = B2B_ARM_SUB_AUTO3; break;
        case RS_FREE:     tx.arm_state.substate = B2B_ARM_SUB_FREE; break;
        default:          tx.arm_state.state = B2B_STATE_PROTECT; break;
        }
        for (unsigned i = 0; i < B2B_ARM_JOINT_COUNT; ++i)
            tx.arm_targets.joint_cdeg[i] = B2B_DegToCdeg(out->joint_deg[i]);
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
