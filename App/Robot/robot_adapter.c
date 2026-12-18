#include "robot_adapter.h"
#include "system_instance.h"
//反馈层用来自动切换状态 
void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback)
{
    uint8_t mask = 0U;
    for (uint8_t i = 0U; i < STEER_BLOCK_FLAG_COUNT; ++i) {
        if (steerInstance.block_flag[i] != 0U) {
            mask |= (uint8_t)(1U << i);
        }
    }
    feedback->photogate_mask = mask;
}
