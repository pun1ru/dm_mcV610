#ifndef ROBOT_MAPPING_H
#define ROBOT_MAPPING_H
#include "robot_types.h"
#include "robot_sm.h"

/* Q_EMPTY_SIG 表示本周期没有操作，不分发给状态机。 */
QSignal RobotMapping_Read(const RobotInput_t *input, const RemoteInput_t *previous, RobotModel *sm);
#endif
