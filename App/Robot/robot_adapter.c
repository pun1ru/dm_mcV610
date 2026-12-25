#include "robot_adapter.h"
#ifndef ROBOT_HOST_TEST
#include "system_instance.h"
#endif

void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback)
{
    *feedback = (RobotFeedback_t){0};
#ifndef ROBOT_HOST_TEST
    if (!b2bInstance.bound) return;
    const bool arm = B2B_Online(&b2bInstance, B2B_ROLE_ARM);
    const bool gimbal = B2B_Online(&b2bInstance, B2B_ROLE_GIMBAL);
    feedback->arm = arm ? LINK_ONLINE : LINK_OFFLINE;
    feedback->gimbal = gimbal ? LINK_ONLINE : LINK_OFFLINE;
    feedback->equipment = arm && gimbal ? EQUIP_UNKNOWN :
                          arm ? EQUIP_ARM : gimbal ? EQUIP_GIMBAL : EQUIP_NONE;
    feedback->valid = !(arm && gimbal);
#endif
}

#define FOLLOW_MAX_SPEED_MPS  2.0f
#define FOLLOW_MAX_YAW_RADPS  1.0f
#define FOLLOW_DEADBAND       0.10f

static float FollowAxis(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    if (value > FOLLOW_DEADBAND) return (value - FOLLOW_DEADBAND) / (1.0f - FOLLOW_DEADBAND);
    if (value < -FOLLOW_DEADBAND) return (value + FOLLOW_DEADBAND) / (1.0f - FOLLOW_DEADBAND);
    return 0.0f;
}

KrabInput_t RobotAdapter_ChassisInput(const Robot_t *robot)
{
    KrabInput_t cmd = {.state = KRAB_PROTECTED};
    const RemoteInput_t *rc = &robot->input.remote;
    if (rc->source != REMOTE_DT7 && rc->source != REMOTE_VT13) return cmd;

    const QStateHandler state = QASM_GET_STATE_HANDLER(&robot->sm);
    if (state == Q_STATE_CAST(&RobotModel_Follow)) cmd.joint_mode = KRAB_JOINT_FOLLOW;
    else if (state == Q_STATE_CAST(&RobotModel_Stair1)) cmd.joint_mode = KRAB_JOINT_STAIR1;
    else if (state == Q_STATE_CAST(&RobotModel_Stair2)) cmd.joint_mode = KRAB_JOINT_STAIR2;
    else if (state == Q_STATE_CAST(&RobotModel_Stair3)) cmd.joint_mode = KRAB_JOINT_STAIR3;
    else if (state == Q_STATE_CAST(&RobotModel_Revolve)) {
        cmd.state = KRAB_NORMAL;
        return cmd;
    } else return cmd;

    // 暂无云台相对角反馈，使用车体系：X 前、Y 左、逆时针为正。
    cmd.state = KRAB_NORMAL;
    cmd.vx_mps = FollowAxis(rc->ly) * FOLLOW_MAX_SPEED_MPS;
    cmd.vy_mps = -FollowAxis(rc->lx) * FOLLOW_MAX_SPEED_MPS;
    cmd.wz_radps = -FollowAxis(rc->rx) * FOLLOW_MAX_YAW_RADPS;
    return cmd;
}
