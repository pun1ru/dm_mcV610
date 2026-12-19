#include "robot_mapping.h"

/* 每周期只取一个意图。首帧仅同步，换源和掉线优先保护。 */
QSignal RobotMapping_Read(const RobotInput_t *input, const RemoteInput_t *previous, RobotModel *sm)
{
    const RemoteInput_t *rc = &input->remote;
    const KeyState_t *keys = input->keys;
    const bool dt7 = rc->source == REMOTE_DT7;
    const bool vt13 = rc->source == REMOTE_VT13;
    if (rc->source != previous->source) {
        return previous->source == REMOTE_NONE ? Q_EMPTY_SIG : remote_lost_SIG;
    }
    if (!dt7 && !vt13) return Q_EMPTY_SIG;
    if (keys[KEY_X].down || (vt13 && keys[KEY_RC_STOP].down)) {
        return disable_SIG;
    }
    if (dt7) {
        const QStateHandler state = QASM_GET_STATE_HANDLER(sm);
        const bool changed = rc->switch_left != previous->switch_left ||
                             rc->switch_right != previous->switch_right;
        const bool up = input->left.up.down;
        const bool pulse = input->wheel.up.pressed || input->wheel.down.pressed;
        const bool stair = state == Q_STATE_CAST(&RobotModel_Stair1) ||
                           state == Q_STATE_CAST(&RobotModel_Stair2) ||
                           state == Q_STATE_CAST(&RobotModel_Stair3);
        if (up && input->right.up.down) {
            if (state != Q_STATE_CAST(&RobotModel_Protect)) return protect_SIG;
            if (input->wheel.up.pressed) return mode_next_SIG;
            if (input->wheel.down.pressed) return mode_prev_SIG;
            return Q_EMPTY_SIG;
        }
        if (up && input->right.mid.down && changed) {
            if (state == Q_STATE_CAST(&RobotModel_Protect)) return enable_SIG;
            if (stair) return stair_exit_SIG;
            if (sm->start_mode == MODE_ARM) return free_SIG;
        }
        if (sm->start_mode == MODE_CHASSIS) {
            if (up && input->right.down.down) {
                if (state == Q_STATE_CAST(&RobotModel_Revolve)) return follow_SIG;
                if (state == Q_STATE_CAST(&RobotModel_Follow) || (stair && pulse)) return Stair_SIG;
            }
            if (up && input->right.mid.down && state == Q_STATE_CAST(&RobotModel_Follow) && pulse)
                return revolve_SIG;
            if (state == Q_STATE_CAST(&RobotModel_Revolve) && input->wheel.mid.pressed)
                return follow_SIG;
        } else if (sm->start_mode == MODE_ARM && input->right.down.down) {
            if (up && changed) {
                return state == Q_STATE_CAST(&RobotModel_master) ? fixed_SIG : ik_exit_SIG;
            }
            if (input->left.mid.down && changed) return ik_SIG;
            if (input->left.mid.down && pulse) return done_SIG;
        }
    }
    if (keys[KEY_E].pressed || (vt13 && keys[KEY_RC_LEFT].long_pressed)) {
        return enable_SIG;
    }
    if (keys[KEY_G].pressed || (vt13 && keys[KEY_RC_RIGHT].released)) {
        return follow_SIG;
    }
    if (keys[KEY_F].pressed || (vt13 && keys[KEY_RC_RIGHT].pressed)) {
        return revolve_SIG;
    }
    return Q_EMPTY_SIG;
}
