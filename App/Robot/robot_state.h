#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include "robot_types.h"
#include "robot_sm.h"

typedef enum {
    ROBOT_UNKNOWN, ROBOT_PROTECTED, ROBOT_ENABLED
} RobotMode_t;

typedef enum {
    RS_UNKNOWN, RS_PROTECT, RS_ENABLE, RS_ARM, RS_FIXED, RS_IK, RS_AUTO,
    RS_AUTO1, RS_AUTO2, RS_AUTO3, RS_SERVANT, RS_PLANNING, RS_FEEDBACK,
    RS_FREE, RS_MASTER, RS_EXCHANGE, RS_REVOLVE, RS_FOLLOW,
    RS_STAIR, RS_STAIR1, RS_STAIR2, RS_STAIR3
} RobotStateId_t;

/* RobotTask 单写的观测快照，不参与控制决策。 */
typedef struct {
    RobotMode_t mode;
    enum StartMode start_mode;       // 保护时预选的启动模式，不代表实际装配
    RobotStateId_t current_state, last_state;
    RemoteSource_t source;           // 接收机类型，键鼠也由接收机转发
    bool remote_online;
    RobotFeedback_t feedback;        // 仅记录实际采集的模块反馈
    enum RobotSignals last_sig;      // event_count 为 0 时无事件
    uint32_t event_count;
    uint32_t transition_count;       // 叶状态变化次数，不含初始化、内部事件
} RobotState_t;

void RobotState_Update(RobotState_t *state, const RobotModel *sm, QSignal sig,
                       RemoteSource_t source, const RobotFeedback_t *feedback);
#endif
