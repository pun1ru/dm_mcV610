#include "robot_state.h"

/* 用 QM 生成的函数标识状态，重新生成时不修改生成文件。 */
static RobotStateId_t StateId(QStateHandler handler)
{
    static const QStateHandler handlers[] = {
        [RS_PROTECT] = Q_STATE_CAST(&RobotModel_Protect),
        [RS_ENABLE] = Q_STATE_CAST(&RobotModel_Enable),
        [RS_ARM] = Q_STATE_CAST(&RobotModel_Arm),
        [RS_FIXED] = Q_STATE_CAST(&RobotModel_Fixed),
        [RS_IK] = Q_STATE_CAST(&RobotModel_IK),
        [RS_AUTO] = Q_STATE_CAST(&RobotModel_Auto),
        [RS_AUTO1] = Q_STATE_CAST(&RobotModel_Auto1),
        [RS_AUTO2] = Q_STATE_CAST(&RobotModel_Auto2),
        [RS_AUTO3] = Q_STATE_CAST(&RobotModel_Auto3),
        [RS_SERVANT] = Q_STATE_CAST(&RobotModel_Servant),
        [RS_PLANNING] = Q_STATE_CAST(&RobotModel_Planning),
        [RS_FEEDBACK] = Q_STATE_CAST(&RobotModel_Feedback),
        [RS_FREE] = Q_STATE_CAST(&RobotModel_Free),
        [RS_MASTER] = Q_STATE_CAST(&RobotModel_master),
        [RS_EXCHANGE] = Q_STATE_CAST(&RobotModel_Exchange),
        [RS_REVOLVE] = Q_STATE_CAST(&RobotModel_Revolve),
        [RS_FOLLOW] = Q_STATE_CAST(&RobotModel_Follow),
        [RS_STAIR] = Q_STATE_CAST(&RobotModel_Stair),
        [RS_STAIR1] = Q_STATE_CAST(&RobotModel_Stair1),
        [RS_STAIR2] = Q_STATE_CAST(&RobotModel_Stair2),
        [RS_STAIR3] = Q_STATE_CAST(&RobotModel_Stair3),
    };
    for (unsigned i = 1U; i < sizeof handlers / sizeof handlers[0]; ++i) {
        if (handlers[i] == handler) return (RobotStateId_t)i;
    }
    return RS_UNKNOWN;
}

void RobotState_Update(RobotState_t *state, const RobotModel *sm, QSignal sig,
                       RemoteSource_t source, const RobotFeedback_t *feedback)
{
    const RobotStateId_t current = StateId(QHsm_state(&sm->super));
    if (state->current_state != current && state->current_state != RS_UNKNOWN) {
        state->last_state = state->current_state;
        ++state->transition_count;
    }
    state->current_state = current;
    state->mode = current == RS_UNKNOWN ? ROBOT_UNKNOWN :
                  current == RS_PROTECT ? ROBOT_PROTECTED : ROBOT_ENABLED;
    state->start_mode = (enum StartMode)sm->start_mode;
    state->source = source;
    state->remote_online = source != REMOTE_NONE;
    state->feedback = *feedback;
    if (sig != Q_EMPTY_SIG) {
        state->last_sig = (enum RobotSignals)sig;
        ++state->event_count;
    }
}
