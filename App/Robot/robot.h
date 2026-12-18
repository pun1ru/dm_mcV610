#ifndef ROBOT_H
#define ROBOT_H

#include "robot_types.h"
#include "robot_sm.h"

typedef struct {
    RobotInput_t input;         //输入
    RobotFeedback_t feedback;   //反馈
    RobotModel sm;              //Model实例 只有Qhsm
} Robot_t;

void Robot_Init(Robot_t *robot);
void Robot_Run(Robot_t *robot);

#endif
