#include "motor_init.h"

#include "Motor.h"
#include "system_instance.h"

static LKMotorConfig_t Station_LkConfig(uint8_t motor_id, uint16_t zero_point, int8_t direction)
{
    const LKMotorConfig_t config =
    {
        .model = LK_MG8016_I6,
        .motor_id = motor_id,
        .feedback_id = 0U,
        .zero_point = zero_point,
        .inverse = direction < 0,
        .control_mode = MODE_TORQUE,
    };
    return config;
}

void Motor_Init(void)
{
    CanInstance_t *can = &can_instances[STATION_DEFAULT_CAN_INDEX];

    const LKMotorConfig_t j0_config = Station_LkConfig(STATION_MOTOR_ID_J0, STATION_ZERO_POINT_J0, STATION_DIRECTION_J0);
    const LKMotorConfig_t j1_config = Station_LkConfig(STATION_MOTOR_ID_J1, STATION_ZERO_POINT_J1, STATION_DIRECTION_J1);
    const LKMotorConfig_t j2_config = Station_LkConfig(STATION_MOTOR_ID_J2, STATION_ZERO_POINT_J2, STATION_DIRECTION_J2);

    LKMotor_Init(&stationJ0Motor, can->can, &j0_config);
    LKMotor_Init(&stationJ1Motor, can->can, &j1_config);
    LKMotor_Init(&stationJ2Motor, can->can, &j2_config);
    /* 反馈回调由 Station_Init 绑到 CAN 实例，这里只创建电机 */
}
