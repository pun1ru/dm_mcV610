#ifndef MOTOR_INIT_H
#define MOTOR_INIT_H

#include "LKMotor.h"
#include "station.h"
#include "system_instance.h"

/* 电机层：创建电机实例，CAN 总线、ID、零点、方向都在这里
 * 必须在 Comm_Register 之后、Comm_Start 之前调用；这里只创建电机，反馈回调由 Station_Init 绑到 CAN 实例上 */

/* 三个电机均为 MG8016E-i6，同在 CAN1 */
#define STATION_DEFAULT_CAN_INDEX       SYSTEM_CAN1_INDEX
#define STATION_MOTOR_ID_J0             1U
#define STATION_MOTOR_ID_J1             2U
#define STATION_MOTOR_ID_J2             3U

/* 零点为 LK 16 位编码器值；方向 1/-1，module_init.c 的观测角和这里的力矩方向共用 */
#define STATION_ZERO_POINT_J0           31000U
#define STATION_ZERO_POINT_J1           29532U
#define STATION_ZERO_POINT_J2           61532U
#define STATION_CALIBRATION_OFFSET_J0   0.0f
#define STATION_CALIBRATION_OFFSET_J1   90.0f
#define STATION_CALIBRATION_OFFSET_J2   (-90.0f)
#define STATION_DIRECTION_J0            (-1)
#define STATION_DIRECTION_J1            (-1)
#define STATION_DIRECTION_J2            1

void Motor_Init(void);

#endif
