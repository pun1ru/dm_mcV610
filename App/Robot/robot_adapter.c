#include "robot_adapter.h"

void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback)
{
    /* 尚未接入板间反馈。 */
    feedback->valid = 0U;
}

#define FOLLOW_MAX_SPEED_MPS  1.0f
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
    if (state == Q_STATE_CAST(&RobotModel_Follow)) {
        // 暂无云台相对角反馈，使用车体系：X 前、Y 左、逆时针为正。
        cmd.state = KRAB_NORMAL;
        cmd.vx_mps = FollowAxis(rc->ly) * FOLLOW_MAX_SPEED_MPS;
        cmd.vy_mps = -FollowAxis(rc->lx) * FOLLOW_MAX_SPEED_MPS;
        cmd.wz_radps = -FollowAxis(rc->rx) * FOLLOW_MAX_YAW_RADPS;
    } else if (state == Q_STATE_CAST(&RobotModel_Revolve) ||
               state == Q_STATE_CAST(&RobotModel_Stair1) ||
               state == Q_STATE_CAST(&RobotModel_Stair2) ||
               state == Q_STATE_CAST(&RobotModel_Stair3)) {
        // 保留原使能行为，不沿用 Follow 的速度。
        cmd.state = KRAB_NORMAL;
    }
    return cmd;
}
