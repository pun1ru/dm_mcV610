#ifndef ROBOT_H
#define ROBOT_H

#include "robot_types.h"

typedef struct {
    RobotInput_t input;
    RobotFeedback_t feedback;
} Robot_t;

void Robot_Init(Robot_t *robot);
void Robot_Run(Robot_t *robot);

#endif
