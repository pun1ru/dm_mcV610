#ifndef ROBOT_ADAPTER_H
#define ROBOT_ADAPTER_H

#include "robot.h"
#include "krab.h"

KrabInput_t RobotAdapter_ChassisInput(const Robot_t *robot);

void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback);

#endif
