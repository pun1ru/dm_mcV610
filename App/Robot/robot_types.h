#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

#include <stdint.h>
#include "../../LibSE/Drivers/RC/remote_types.h"
#include "../../LibSE/Algorithm/Key/key.h"

typedef struct {
    RemoteInput_t remote;
    KeyState_t keys[REMOTE_KEY_COUNT];
    uint8_t initialized;
} RobotInput_t;

typedef struct {
    uint8_t photogate_mask;
} RobotFeedback_t;

#endif
