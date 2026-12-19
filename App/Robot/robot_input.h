#ifndef ROBOT_INPUT_H
#define ROBOT_INPUT_H

#include "robot_types.h"

void RobotInput_Update(RobotInput_t *input);
void RobotInput_Apply(RobotInput_t *input, const RemoteInput_t *sample, uint32_t now_ms);

#endif
