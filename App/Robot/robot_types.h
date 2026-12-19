#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

#include <stdint.h>
#include "../../LibSE/Drivers/RC/remote_types.h"
#include "../../LibSE/Algorithm/Key/key.h"

typedef struct {
    RemoteInput_t remote;
    KeyState_t keys[REMOTE_KEY_COUNT];
    SwitchState_t left, right, mode, wheel;
    uint8_t initialized;
} RobotInput_t;

typedef enum { EQUIP_UNKNOWN, EQUIP_NONE, EQUIP_ARM, EQUIP_GIMBAL } RobotEquipment_t;
typedef enum { LINK_UNKNOWN, LINK_OFFLINE, LINK_ONLINE } RobotLink_t;

typedef struct {
    uint8_t valid;
    RobotEquipment_t equipment;
    RobotLink_t chassis, arm, gimbal; // 未接入板间反馈时保持 LINK_UNKNOWN
} RobotFeedback_t;

#endif
