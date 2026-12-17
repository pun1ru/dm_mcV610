#include "robot_adapter.h"

void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback)
{
    /* 通用模板尚无业务模块；应用工程在这里读取模块反馈。 */
    feedback->valid = 0U;
}
