#ifndef ROBOT_H
#define ROBOT_H

#include "FreeRTOS.h"
#include "robot_types.h"
#include "robot_sm.h"
#include "robot_state.h"
#include "krab.h"

/* 决策层每周期产出的模块指令，由 RobotTask 投递到对应模块任务队列 */
typedef struct {
    KrabInput_t chassis;
    /* 反馈有效时才允许使能；接管时锁存实际角。 */
    bool gimbal_valid, arm_valid;
    uint32_t feedback_ms;
    RobotStateId_t hold_state;
    float yaw_deg, pitch_deg;
    float joint_deg[7];
} RobotOutput_t;

/* RobotTask -> KrabChassisTask 队列元素由 Krab 模块定义为 KrabCmdMail_t */
typedef KrabCmdMail_t RobotChassisMail_t;

typedef struct {
    RobotInput_t input;         //输入
    RobotFeedback_t feedback;   //反馈
    RobotModel sm;              //Model实例 只有Qhsm
    RobotState_t state;         //整机状态快照
    RobotOutput_t output;       //本周期模块指令
} Robot_t;

void Robot_Init(Robot_t *robot);
void Robot_Run(Robot_t *robot);
/* 把本周期 output 投递到各模块任务队列，并更新双板指令 */
void Robot_Publish(const Robot_t *robot);

#endif
