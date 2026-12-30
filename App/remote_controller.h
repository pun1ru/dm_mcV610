#ifndef REMOTE_CONTROLLER_H
#define REMOTE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "arm.h"
#include "b2b.h"

/* 两个遥操档都让 seven_diy 保持 ARM_MASTER。这里记录请求的主臂模式，
 * 实际使能状态由 big7axisarm 的双板状态机和电机保护条件决定。 */
typedef enum {
    REMOTE_CONTROLLER_PROTECTED = 0,
    REMOTE_CONTROLLER_SERVANT = 1, /* 左上右下，发送七轴关节目标 */
    REMOTE_CONTROLLER_FREE = 2,    /* 左上右中，主臂自主使能，不跟随控制器 */
} RemoteControllerState_t;

typedef struct {
    B2B_t *link;
    RemoteControllerState_t state;
} RemoteController_t;

void RemoteController_Init(RemoteController_t *rc, B2B_t *link);
/* 在 Arm_Run 后复核本机状态。退出遥操、掉线或本机保护时发送保护帧。 */
void RemoteController_Run(RemoteController_t *rc, const Arm_t *arm,
                          uint32_t now_ms, RemoteControllerState_t requested);

#endif
