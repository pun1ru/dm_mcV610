#include "motor_init.h"

#include "Motor.h"
#include "system_instance.h"
//宏定义，电机绑定的can总线，电机型号，电机ID，电机反馈ID，电机零点，电机方向，控制模式
//inverse 只影响力矩/电流指令方向（各驱动内部取反），不改变反馈，也不影响观测角
//关节观测角的正负由 module_init.c 里 ArmConfig.param.direction 决定，见 arm_kinematics 的 Arm_UpdateJointAngle

//六轴臂：J0 在 CAN3，J1~J2 在 CAN2，J3~J5 在 CAN1
//J0 大Yaw MG8016-i6 / J1 大Pitch RS04 / J2 小Pitch RS03 / J3 RollB 为 DM4340，J4 PitchF、J5 RollF 为 DM4310
#define ARM_CAN1_INDEX                SYSTEM_CAN1_INDEX
#define ARM_CAN2_INDEX                SYSTEM_CAN2_INDEX
#define ARM_CAN3_INDEX                SYSTEM_CAN3_INDEX

#define ARM_LK_CONTROL_MODE           MODE_TORQUE
#define ARM_RS_CONTROL_MODE           MODE_TORQUE
#define ARM_DM_CONTROL_MODE           MODE_MIT

//零点单位随电机类型：
//  LK：16 位编码器值（0~65535）
//  RS：位置 [-12.57, 12.57] rad 线性映射到 0~65535 的原始值
//  DM：位置 [P_MIN, P_MAX] 线性映射到 0~65535 的原始值，P 范围见 s_dmLsb*
//零点使用当前实机标定值。

//J0 大Yaw MG8016-i6，CAN3，指令/回包 ID 0x141
#define ARM_J0_MOTOR_MODEL            LK_MG8016_I6
#define ARM_J0_MOTOR_ID               1U
#define ARM_J0_FEEDBACK_ID            (LK_CAN_COMMAND_ID_BASE + ARM_J0_MOTOR_ID)
#define ARM_J0_ZERO_POINT             51003U
#define ARM_J0_INVERSE                true      // 与 ARM_DIRECTION_J0=-1 同号
//J1 大Pitch RS04，CAN2
#define ARM_J1_MOTOR_ID               2U
#define ARM_J1_MASTER_ID              0U        //老工程 MASTER_ID = 0
#define ARM_J1_ZERO_POINT             40956U
#define ARM_J1_INVERSE                false     // 与 ARM_DIRECTION_J1=+1 同号
//J2 小Pitch RS03，CAN2
#define ARM_J2_MOTOR_ID               1U
#define ARM_J2_MASTER_ID              0U
#define ARM_J2_ZERO_POINT             36118U
#define ARM_J2_INVERSE                true      // 与 ARM_DIRECTION_J2=-1 同号
//CAN1 按老工程标签：Gripper=1、RollF=2、PitchF=3、RollB=4。
#define ARM_GRIPPER_MOTOR_ID          1U
#define ARM_GRIPPER_FEEDBACK_ID       0x11U
#define ARM_GRIPPER_ZERO_POINT        9501U     //按老工程 InitAngle 和新的 P±3.14159 换算，实机需复核
#define ARM_GRIPPER_INVERSE           false
//J3 RollB DM4340（减速比 40），CAN1
#define ARM_J3_MOTOR_ID               4U
#define ARM_J3_FEEDBACK_ID            0x14U
#define ARM_J3_ZERO_POINT             65139U
#define ARM_J3_INVERSE                false     // 与 ARM_DIRECTION_J3=+1 同号
//J4 PitchF DM4310，CAN1
#define ARM_J4_MOTOR_ID               3U
#define ARM_J4_FEEDBACK_ID            0x13U
#define ARM_J4_ZERO_POINT             31785U
#define ARM_J4_INVERSE                true      // 与 ARM_DIRECTION_J4=-1 同号
//J5 RollF DM4310，CAN1
#define ARM_J5_MOTOR_ID               2U
#define ARM_J5_FEEDBACK_ID            0x12U
#define ARM_J5_ZERO_POINT             55087U
#define ARM_J5_INVERSE                true      // 与 ARM_DIRECTION_J5=-1 同号

//四只 CAN1 电机的 LSB 必须与各自电机上位机里的 PMAX/VMAX/TMAX 一致。
//字段顺序：p_min p_max v_min v_max kp_min kp_max kd_min kd_max t_min t_max
static const LSB s_dmLsbGripper =
{
    -3.14159f, 3.14159f, -30.0f, 30.0f,
    0.0f, 500.0f, 0.0f, 5.0f,
    -10.0f, 10.0f,
};
static const LSB s_dmLsbPitchF =
{
    -3.14159f, 3.14159f, -30.0f, 30.0f,
    0.0f, 500.0f, 0.0f, 5.0f,
    -10.0f, 10.0f,
};
static const LSB s_dmLsbRollF =
{
    -3.14159f, 3.14159f, -45.0f, 45.0f,
    0.0f, 500.0f, 0.0f, 5.0f,
    -18.0f, 18.0f,
};
static const LSB s_dmLsbRollB =
{
    -3.14159f, 3.14159f, -10.0f, 10.0f,
    0.0f, 500.0f, 0.0f, 5.0f,
    -28.0f, 28.0f,
};

static RSMotorConfig_t Motor_RsConfig(RSMotorModel_t model, uint8_t motor_id, uint8_t master_id,
                                      uint16_t zero_point, bool inverse)
{
    const RSMotorConfig_t config =
    {
        .model = model,
        .motor_id = motor_id,
        .master_id = master_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = ARM_RS_CONTROL_MODE,
    };
    return config;
}

static DMMotorConfig_t Motor_DmConfig(MotorType_t motor_type, uint16_t motor_id, uint16_t feedback_id,
                                      uint16_t zero_point, bool inverse, const LSB *lsb)
{
    const DMMotorConfig_t config =
    {
        .motor_type = motor_type,
        .motor_id = motor_id,
        .feedback_id = feedback_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = ARM_DM_CONTROL_MODE,
        .lsb = *lsb,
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
    CanInstance_t *can3 = &can_instances[ARM_CAN3_INDEX];

    const LKMotorConfig_t j0_config = Motor_LkConfig(ARM_J0_MOTOR_MODEL, ARM_J0_MOTOR_ID,
                                                     ARM_J0_FEEDBACK_ID, ARM_J0_ZERO_POINT, ARM_J0_INVERSE);
    const RSMotorConfig_t j1_config = Motor_RsConfig(RS04, ARM_J1_MOTOR_ID, ARM_J1_MASTER_ID,
                                                     ARM_J1_ZERO_POINT, ARM_J1_INVERSE);
    const RSMotorConfig_t j2_config = Motor_RsConfig(RS03, ARM_J2_MOTOR_ID, ARM_J2_MASTER_ID,
                                                     ARM_J2_ZERO_POINT, ARM_J2_INVERSE);
    const DMMotorConfig_t j3_config = Motor_DmConfig(DM_4340, ARM_J3_MOTOR_ID, ARM_J3_FEEDBACK_ID,
                                                     ARM_J3_ZERO_POINT, ARM_J3_INVERSE, &s_dmLsbRollB);
    const DMMotorConfig_t j4_config = Motor_DmConfig(DM_4310, ARM_J4_MOTOR_ID, ARM_J4_FEEDBACK_ID,
                                                     ARM_J4_ZERO_POINT, ARM_J4_INVERSE, &s_dmLsbPitchF);
    const DMMotorConfig_t j5_config = Motor_DmConfig(DM_4310, ARM_J5_MOTOR_ID, ARM_J5_FEEDBACK_ID,
                                                     ARM_J5_ZERO_POINT, ARM_J5_INVERSE, &s_dmLsbRollF);
    const DMMotorConfig_t gripper_config = Motor_DmConfig(
        DM_4310, ARM_GRIPPER_MOTOR_ID, ARM_GRIPPER_FEEDBACK_ID,
        ARM_GRIPPER_ZERO_POINT, ARM_GRIPPER_INVERSE, &s_dmLsbGripper);

    LKMotor_Init(&armJ0Motor, can3->can, &j0_config);
    RSMotor_Init(&armJ1Motor, can2->can, &j1_config);
    RSMotor_Init(&armJ2Motor, can2->can, &j2_config);
    DMMotor_Init(&armJ3Motor, can1->can, &j3_config);
    DMMotor_Init(&armJ4Motor, can1->can, &j4_config);
    DMMotor_Init(&armJ5Motor, can1->can, &j5_config);
    DMMotor_Init(&armGripperMotor, can1->can, &gripper_config);
    //反馈回调由六轴臂模块在 Arm_Init 里绑到 CAN 实例，这里只创建电机
}
