#include "robot_mapping.h"

static bool BothUp(const RemoteInput_t *rc)
{
    return rc->switch_left == SW_UP && rc->switch_right == SW_UP;
}

/* 每周期只取一个意图。首帧仅同步，换源和掉线优先保护。 */
QSignal RobotMapping_Read(const RobotInput_t *input, const RemoteInput_t *previous)
{
    const RemoteInput_t *rc = &input->remote;
    const KeyState_t *keys = input->keys;
    const bool dt7 = rc->source == REMOTE_DT7;
    const bool vt13 = rc->source == REMOTE_VT13;
    if (rc->source != previous->source) {
        return previous->source == REMOTE_NONE ? Q_EMPTY_SIG : remote_lost_SIG;
    }
    if (!dt7 && !vt13) return Q_EMPTY_SIG;
    if (keys[KEY_X].down || (vt13 && keys[KEY_RC_STOP].down) || (dt7 && BothUp(rc))) {
        return disable_SIG;
    }
    if (keys[KEY_E].pressed || (vt13 && keys[KEY_RC_LEFT].long_pressed) ||
        (dt7 && BothUp(previous) && rc->switch_left == SW_MID && rc->switch_right == SW_UP)) {
        return enable_SIG;
    }
    if (keys[KEY_G].pressed || (vt13 && keys[KEY_RC_RIGHT].released) ||
        (dt7 && previous->switch_right == SW_DOWN && rc->switch_right == SW_MID)) {
        return follow_SIG;
    }
    if (keys[KEY_F].pressed || (vt13 && keys[KEY_RC_RIGHT].pressed) ||
        (dt7 && previous->switch_right == SW_MID && rc->switch_right == SW_DOWN)) {
        return revolve_SIG;
    }
    return Q_EMPTY_SIG;
}
