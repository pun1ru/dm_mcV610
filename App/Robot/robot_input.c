#include "robot_input.h"
#include "../../LibSE/Drivers/RC/remote_input.h"
#include "system_define.h"
#include "system_instance.h"
#include "task.h"

static const KeyTiming_t key_timing = {500U, 100U};

void RobotInput_Update(RobotInput_t *input)
{
    RemoteInput_t remote = Remote_Read(&remoteReceiver);
    const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    /* 首帧、掉线及协议切换只同步按键电平，不制造点击/长按事件。 */
    if (!input->initialized || remote.source == REMOTE_NONE ||
        input->remote.source != remote.source) {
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
    input->remote = remote;
}
