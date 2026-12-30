#include "remote_controller.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void RemoteController_Publish(RemoteController_t *rc, const Arm_t *arm,
                                     uint32_t now_ms)
{
    B2BData_t tx = {0};

    tx.timestamp_ms = now_ms;
    if (rc->state == REMOTE_CONTROLLER_FREE)
    {
        /* FREE 仍需 0x310~0x312 完整帧组。目标字段保持零，主臂不使用这些角度。
         * 此档不编码控制器多圈角，避免 J5/J6 的圈数阻止主臂进入 ARM_ENABLE。 */
        tx.arm_state.state = B2B_STATE_ENABLE;
        tx.arm_state.substate = B2B_ARM_SUB_FREE;
    }
    else if (rc->state == REMOTE_CONTROLLER_SERVANT)
    {
        bool valid = true;
        for (uint8_t i = 0U; i < B2B_ARM_JOINT_COUNT; ++i)
        {
            const float deg = arm->observer.joint_deg[i];
            if (!isfinite(deg) || deg < -327.68f || deg > 327.67f)
            {
                valid = false;
                break;
            }
            tx.arm_targets.joint_cdeg[i] = B2B_DegToCdeg(deg);
        }
        if (valid)
        {
            tx.arm_state.state = B2B_STATE_ENABLE;
            tx.arm_state.substate = B2B_ARM_SUB_SERVANT;
        }
        else
        {
            /* 角度非有限或超 int16 0.01deg 表示范围：本周期发保护，别发饱和值 */
            tx.arm_state.state = B2B_STATE_PROTECT;
        }
    }
    else
    {
        tx.arm_state.state = B2B_STATE_PROTECT;
    }
    /* flags / extra 保持 0；B2B_Input 整份覆盖 tx，所以每周期重新组装 */
    B2B_Input(rc->link, &tx);
    B2B_Transmit(rc->link, now_ms);
}

void RemoteController_Init(RemoteController_t *rc, B2B_t *link)
{
    if (rc == NULL)
    {
        return;
    }
    rc->link = link;
    rc->state = REMOTE_CONTROLLER_PROTECTED;
}

void RemoteController_Run(RemoteController_t *rc, const Arm_t *arm,
                          uint32_t now_ms, RemoteControllerState_t requested)
{
    if (rc == NULL || rc->link == NULL || arm == NULL)
    {
        return;
    }

    /* 先 Update：用 0x318 心跳刷新 online/active_peer，再决定发什么 */
    B2B_Update(rc->link, now_ms);

    const bool remote_mode = requested == REMOTE_CONTROLLER_FREE ||
                             requested == REMOTE_CONTROLLER_SERVANT;
    const RemoteControllerState_t next = (remote_mode && arm->state == ARM_MASTER)
                                             ? requested : REMOTE_CONTROLLER_PROTECTED;
    if (next != rc->state)
    {
        /* 包括 FREE 与 SERVANT 互切，立即调度整组帧，不等 50 ms 周期 */
        memset(rc->link->tx_started, 0, sizeof rc->link->tx_started);
        rc->state = next;
    }
    RemoteController_Publish(rc, arm, now_ms);
}
