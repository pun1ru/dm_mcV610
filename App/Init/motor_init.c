#include "system_init.h"

#include "Motor.h"
#include "system_instance.h"
//宏定义，电机绑定的can总线，电机型号，电机ID，电机反馈ID，电机零点，电机方向，控制模式
//注意这里的inverse只翻了力矩方向，就是你定义的正力矩对应的正确方向，观测方向由模块自己决定是不是使用
// Pitch DM4310: verify feedback ID and calibrate encoder zero before enabling output.
#define GIMBAL_PITCH_CAN_INDEX        SYSTEM_CAN2_INDEX
#define GIMBAL_PITCH_MOTOR_TYPE      DM_4310
#define GIMBAL_PITCH_MOTOR_ID         0x06U
#define GIMBAL_PITCH_FEEDBACK_ID      0x016U
#define GIMBAL_PITCH_ZERO_POINT       32768U
#define GIMBAL_PITCH_INVERSE          false
#define GIMBAL_PITCH_CONTROL_MODE     MODE_MIT
#define STIR_MOTOR_CAN               SYSTEM_CAN3_INDEX
#define STIR_MOTOR_ID                0x08U
#define STIR_FEEDBACK_ID             0x018U
#define STIR_PMAX_RAD                106.76f
//shooter 摩擦轮，3个C620共用0x200一帧*
#define SHOOTER_FRIC_CAN_INDEX        SYSTEM_CAN1_INDEX
#define SHOOTER_FRIC_TX_ID            0x200U
#define SHOOTER_FRIC_MOTOR_TYPE       RM_C620
#define SHOOTER_FRIC_MOTOR_MODE       RM_CURRENT
#define SHOOTER_FRIC_CONTROL_MODE     MODE_CURRENT
#define SHOOTER_FRIC_LEFT_MOTOR_ID    1U
#define SHOOTER_FRIC_LEFT_INVERSE     true
#define SHOOTER_FRIC_RIGHT_MOTOR_ID   2U
#define SHOOTER_FRIC_RIGHT_INVERSE    false
#define SHOOTER_FRIC_UP_MOTOR_ID      3U
#define SHOOTER_FRIC_UP_INVERSE       false

void Motor_Init(void)
{
    const DMMotorConfig_t gimbal_pitch_config =
    {
        .motor_type = GIMBAL_PITCH_MOTOR_TYPE,
        .motor_id = GIMBAL_PITCH_MOTOR_ID,
        .feedback_id = GIMBAL_PITCH_FEEDBACK_ID,
        .zero_point = GIMBAL_PITCH_ZERO_POINT,
        .inverse = GIMBAL_PITCH_INVERSE,
        .control_mode = GIMBAL_PITCH_CONTROL_MODE,
    };
    const RMMotorConfig_t shooter_fric_config[SHOOTER_FRIC_COUNT] =
    {
        [SHOOTER_FRIC_LEFT] =
        {
            .motor_type = SHOOTER_FRIC_MOTOR_TYPE,
            .mode = SHOOTER_FRIC_MOTOR_MODE,
            .motor_id = SHOOTER_FRIC_LEFT_MOTOR_ID,
            .inverse = SHOOTER_FRIC_LEFT_INVERSE,
            .control_mode = SHOOTER_FRIC_CONTROL_MODE,
        },
        [SHOOTER_FRIC_RIGHT] =
        {
            .motor_type = SHOOTER_FRIC_MOTOR_TYPE,
            .mode = SHOOTER_FRIC_MOTOR_MODE,
            .motor_id = SHOOTER_FRIC_RIGHT_MOTOR_ID,
            .inverse = SHOOTER_FRIC_RIGHT_INVERSE,
            .control_mode = SHOOTER_FRIC_CONTROL_MODE,
        },
        [SHOOTER_FRIC_UP] =
        {
            .motor_type = SHOOTER_FRIC_MOTOR_TYPE,
            .mode = SHOOTER_FRIC_MOTOR_MODE,
            .motor_id = SHOOTER_FRIC_UP_MOTOR_ID,
            .inverse = SHOOTER_FRIC_UP_INVERSE,
            .control_mode = SHOOTER_FRIC_CONTROL_MODE,
        },
    };
    DMMotor_Init(&gimbalPitchMotor, can_instances[GIMBAL_PITCH_CAN_INDEX].can, &gimbal_pitch_config);

    const DMMotorConfig_t stir_config =
    {
        .motor_type = DM_4310,
        .motor_id = STIR_MOTOR_ID,
        .feedback_id = STIR_FEEDBACK_ID,
        .control_mode = MODE_POSITION,
        .direct_multi_turn = true,
        .lsb = {
            .p_min = -STIR_PMAX_RAD, .p_max = STIR_PMAX_RAD,
            .v_min = DM4310_V_MIN, .v_max = DM4310_V_MAX,
            .t_min = DM4310_T_MIN, .t_max = DM4310_T_MAX,
            .kp_min = DM4310_KP_MIN, .kp_max = DM4310_KP_MAX,
            .kd_min = DM4310_KD_MIN, .kd_max = DM4310_KD_MAX,
        },
    };
    DMMotor_Init(&stirMotor, can_instances[STIR_MOTOR_CAN].can, &stir_config);
    //RM电机组声明
    RMMotorGroup_Init(&shooterFricGroup, can_instances[SHOOTER_FRIC_CAN_INDEX].can, SHOOTER_FRIC_TX_ID);
    for (uint8_t i = 0U; i < SHOOTER_FRIC_COUNT; ++i)
    {
        RMMotor_Init(&shooterFricMotor[i], &shooterFricGroup, &shooter_fric_config[i]);
    }
}
