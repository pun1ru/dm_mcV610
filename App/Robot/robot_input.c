#include "robot_input.h"
#ifndef ROBOT_HOST_TEST
#include "../../LibSE/Drivers/RC/remote_input.h"
#include "system_define.h"
#include "system_instance.h"
#include "task.h"
#endif

static const KeyTiming_t key_timing = {500U, 100U};

static KeyPosition_t Position(RemoteSwitch_t sw)
{
    switch (sw) {
    case SW_UP: return KEY_POS_UP;
    case SW_MID: return KEY_POS_MID;
    case SW_DOWN: return KEY_POS_DOWN;
    default: return KEY_POS_NONE;
    }
}

#ifndef ROBOT_HOST_TEST
void RobotInput_Update(RobotInput_t *input)
{
    RemoteInput_t remote = Remote_Read(&remoteReceiver);
    const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    RobotInput_Apply(input, &remote, now_ms);
}
#endif

void RobotInput_Apply(RobotInput_t *input, const RemoteInput_t *sample, uint32_t now_ms)
{
    const RemoteInput_t remote = *sample;
    /* 首帧、掉线及协议切换只同步按键电平，不制造点击/长按事件。 */
    const bool reset = !input->initialized || remote.source == REMOTE_NONE ||
                       input->remote.source != remote.source;
    if (reset) {
        for (uint32_t i = 0U; i < REMOTE_KEY_COUNT; ++i) {
            Key_Reset(&input->keys[i], (remote.buttons & (1UL << i)) != 0U);
        }
        input->initialized = 1U;
    } else {
        for (uint32_t i = 0U; i < REMOTE_KEY_COUNT; ++i) {
            Key_Update(&input->keys[i], (remote.buttons & (1UL << i)) != 0U,
                       now_ms, &key_timing);
        }
    }
    const bool dt7 = remote.source == REMOTE_DT7;
    const bool vt13 = remote.source == REMOTE_VT13;
    const KeyPosition_t wheel = (dt7 || vt13) ? KeySwitch_Analog(remote.wheel,
        reset ? KEY_POS_NONE : input->wheel.position, 0.8f, 0.3f) : KEY_POS_NONE;
    KeySwitch_Update(&input->left, dt7 ? Position(remote.switch_left) : KEY_POS_NONE, reset, now_ms, &key_timing);
    KeySwitch_Update(&input->right, dt7 ? Position(remote.switch_right) : KEY_POS_NONE, reset, now_ms, &key_timing);
    KeySwitch_Update(&input->mode, vt13 ? Position(remote.mode_sw) : KEY_POS_NONE, reset, now_ms, &key_timing);
    KeySwitch_Update(&input->wheel, wheel, reset, now_ms, &key_timing);
    input->remote = remote;
}
