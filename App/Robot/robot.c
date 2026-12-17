#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"

void Robot_Init(Robot_t *robot)
{
    *robot = (Robot_t){0};
}

/* 由 RobotTask 独占，后续机器人决策在输入和反馈更新后执行。 */
void Robot_Run(Robot_t *robot)
{
    RobotInput_Update(&robot->input);
    RobotAdapter_ReadFeedback(&robot->feedback);
}
