#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"
#include "robot_mapping.h"

void Robot_Init(Robot_t *robot)
{
    *robot = (Robot_t){0};
    QHsm_ctor(&robot->sm.super, Q_STATE_CAST(&RobotModel_initial));//Qhsm构造函数
    QASM_INIT(&robot->sm, NULL, 0U);//启动 state machine
    RobotState_Update(&robot->state, &robot->sm, Q_EMPTY_SIG, REMOTE_NONE, &robot->feedback);
}

/* 仅由 RobotTask 分发事件，禁止从接收中断直接调用。 */
void Robot_Run(Robot_t *robot)
{
    const RemoteInput_t previous = robot->input.remote;
    RobotInput_Update(&robot->input);
    RobotAdapter_ReadFeedback(&robot->feedback);
    const QSignal sig = RobotMapping_Read(&robot->input, &previous, &robot->sm);
    if (sig != Q_EMPTY_SIG) {
        QEvt const event = QEVT_INITIALIZER(sig);
        QASM_DISPATCH(&robot->sm, &event, 0U);
    }
    RobotState_Update(&robot->state, &robot->sm, sig, robot->input.remote.source, &robot->feedback);
}
