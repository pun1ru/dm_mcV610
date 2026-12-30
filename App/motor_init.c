#include "motor_init.h"

#include "Motor.h"
#include "system_instance.h"
//宏定义，电机绑定的can总线，电机型号，电机ID，电机反馈ID，电机零点，电机方向，控制模式
//inverse 只影响力矩/电流指令方向（各驱动内部取反），不改变反馈，也不影响观测角
//关节观测角的正负由 module_init.c 里 ArmConfig.param.direction 决定，见 arm_kinematics 的 Arm_UpdateJointAngle

//J0~J3 在 CAN1，J4~J6 在 CAN2
#define ARM_CAN1_INDEX                SYSTEM_CAN1_INDEX
#define ARM_CAN2_INDEX                SYSTEM_CAN2_INDEX

//GM6020
#define ARM_RM_TX_ID_LOW              0x1FEU
#define ARM_RM_TX_ID_HIGH             0x2FEU
#define ARM_RM_MOTOR_TYPE             RM_GM6020
#define ARM_RM_MOTOR_MODE             RM_CURRENT
#define ARM_RM_CONTROL_MODE           MODE_TORQUE
//DM 的 zero_point 是 MIT 位置映射下的原始值（0~65535 线性映射到 P_MIN~P_MAX），各关节不同，见下面 J1/J3
#define ARM_DM_CONTROL_MODE           MODE_MIT
// 末三轴 LK 控制方式：1 = 多圈角度控制模式2/0xA4，0 = 原力矩模式/0xA1
#define ARM_LK_USE_MULTI_ANGLE_MODE2  0U
#if ARM_LK_USE_MULTI_ANGLE_MODE2
#define ARM_LK_CONTROL_MODE           MODE_POSITION
#else
#define ARM_LK_CONTROL_MODE           MODE_TORQUE
#endif
//MF4005 有 25T 和 40T 两种绕组，扭矩常数不同，装的是哪种需要确认 是25T
#define ARM_J4_MOTOR_MODEL            LK_MF4015
//J0 GM6020，拨码 ID 3，发送 0x1FE，反馈 0x207
#define ARM_J0_MOTOR_ID               3U
#define ARM_J0_ZERO_POINT             2030U     // module_init.c: ARM_ZERO_J0
#define ARM_J0_INVERSE                true     // ARM_DIRECTION_J0 = -1
//J1 DM-J4310，MIT 模式发送 ID 即电机 CAN ID，反馈 ID 是电机的 MST_ID
#define ARM_J1_MOTOR_ID               0x01U
#define ARM_J1_FEEDBACK_ID            0x11U
#define ARM_J1_ZERO_POINT             35000U    // module_init.c: ARM_ZERO_J1
#define ARM_J1_INVERSE                false
//J2 GM6020，拨码 ID 7，发送 0x2FE，反馈 0x20B
#define ARM_J2_MOTOR_ID               7U
#define ARM_J2_ZERO_POINT             6800U     // 与 module_init.c 的 ARM_ZERO_J2 一致
#define ARM_J2_INVERSE                false     // ARM_DIRECTION_J2 = +1
//J3 DM-J4310，反馈 ID 是电机的 MST_ID
#define ARM_J3_MOTOR_ID               0x02U
#define ARM_J3_FEEDBACK_ID            0x12U
#define ARM_J3_ZERO_POINT             5050U     // module_init.c: ARM_ZERO_J3
#define ARM_J3_INVERSE                true      // ARM_DIRECTION_J3 = -1，反转电流指令
//J4: after the J4/J6 swap, J4 uses the former J6 motor (MF4015, 0x146).
#define ARM_J4_MOTOR_ID               6U
#define ARM_J4_FEEDBACK_ID            (LK_CAN_COMMAND_ID_BASE + ARM_J4_MOTOR_ID)
#define ARM_J4_ZERO_POINT             35200U    // 与 module_init.c 的 ARM_ZERO_J4 一致
#define ARM_J4_INVERSE                true     // ARM_DIRECTION_J4 = -1
//J5 MF4015，0x141
#define ARM_J5_MOTOR_ID               1U
#define ARM_J5_FEEDBACK_ID            (LK_CAN_COMMAND_ID_BASE + ARM_J5_MOTOR_ID)
#define ARM_J5_ZERO_POINT             33500U    // 与 module_init.c 的 ARM_ZERO_J5 一致
#define ARM_J5_INVERSE                false     // ARM_DIRECTION_J5 = +1
//J6: after the J4/J6 swap, J6 uses the former J4 motor (MF4005, 0x142).
#define ARM_J6_MOTOR_MODEL            LK_MF4005_25T
#define ARM_J6_MOTOR_ID               2U
#define ARM_J6_FEEDBACK_ID            (LK_CAN_COMMAND_ID_BASE + ARM_J6_MOTOR_ID)
#define ARM_J6_ZERO_POINT             52365U    // J4/J6 对调后重新标定（2026-11-01），须与 module_init.c 的 ARM_ZERO_J6 一致
#define ARM_J6_INVERSE                false     // ARM_DIRECTION_J6 = +1

static RMMotorConfig_t Motor_RmConfig(uint8_t motor_id, uint16_t zero_point, bool inverse)
{
    const RMMotorConfig_t config =
    {
        .motor_type = ARM_RM_MOTOR_TYPE,
        .mode = ARM_RM_MOTOR_MODE,
        .motor_id = motor_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = ARM_RM_CONTROL_MODE,
    };
    return config;
}

static DMMotorConfig_t Motor_DmConfig(uint16_t motor_id, uint16_t feedback_id,
                                      uint16_t zero_point, bool inverse)
{
    const DMMotorConfig_t config =
    {
        .motor_type = DM_4310,
        .motor_id = motor_id,
        .feedback_id = feedback_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = ARM_DM_CONTROL_MODE,
    };
    return config;
}

static LKMotorConfig_t Motor_LkConfig(LKMotorModel_t model, uint8_t motor_id,
                                      uint16_t feedback_id, uint16_t zero_point, bool inverse)
{
    const LKMotorConfig_t config =
    {
        .model = model,
        .motor_id = motor_id,
        .feedback_id = feedback_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = ARM_LK_CONTROL_MODE,
    };
    return config;
}

void Motor_Init(void)
{
    CanInstance_t *can1 = &can_instances[ARM_CAN1_INDEX];
    CanInstance_t *can2 = &can_instances[ARM_CAN2_INDEX];

    const RMMotorConfig_t j0_config = Motor_RmConfig(ARM_J0_MOTOR_ID, ARM_J0_ZERO_POINT,
                                                     ARM_J0_INVERSE);
    const DMMotorConfig_t j1_config = Motor_DmConfig(ARM_J1_MOTOR_ID, ARM_J1_FEEDBACK_ID,
                                                     ARM_J1_ZERO_POINT, ARM_J1_INVERSE);
    const RMMotorConfig_t j2_config = Motor_RmConfig(ARM_J2_MOTOR_ID, ARM_J2_ZERO_POINT,
                                                     ARM_J2_INVERSE);
    const DMMotorConfig_t j3_config = Motor_DmConfig(ARM_J3_MOTOR_ID, ARM_J3_FEEDBACK_ID,
                                                     ARM_J3_ZERO_POINT, ARM_J3_INVERSE);
    const LKMotorConfig_t j4_config = Motor_LkConfig(ARM_J4_MOTOR_MODEL, ARM_J4_MOTOR_ID,
                                                     ARM_J4_FEEDBACK_ID, ARM_J4_ZERO_POINT, ARM_J4_INVERSE);
    const LKMotorConfig_t j5_config = Motor_LkConfig(LK_MF4015, ARM_J5_MOTOR_ID,
                                                     ARM_J5_FEEDBACK_ID, ARM_J5_ZERO_POINT, ARM_J5_INVERSE);
    const LKMotorConfig_t j6_config = Motor_LkConfig(ARM_J6_MOTOR_MODEL, ARM_J6_MOTOR_ID,
                                                     ARM_J6_FEEDBACK_ID, ARM_J6_ZERO_POINT, ARM_J6_INVERSE);

    //RM电机组声明，J0 和 J2 的 ID 不在同一段，各占一个发送帧
    RMMotorGroup_Init(&armRmGroupLow, can1->can, ARM_RM_TX_ID_LOW);
    RMMotorGroup_Init(&armRmGroupHigh, can1->can, ARM_RM_TX_ID_HIGH);
    RMMotor_Init(&armJ0Motor, &armRmGroupLow, &j0_config);
    DMMotor_Init(&armJ1Motor, can1->can, &j1_config);
    RMMotor_Init(&armJ2Motor, &armRmGroupHigh, &j2_config);
    DMMotor_Init(&armJ3Motor, can1->can, &j3_config);
    LKMotor_Init(&armJ4Motor, can2->can, &j4_config);
    LKMotor_Init(&armJ5Motor, can2->can, &j5_config);
    LKMotor_Init(&armJ6Motor, can2->can, &j6_config);
    //反馈回调由七轴臂模块在 Arm_Init 里绑到 CAN 实例，这里只创建电机
}
