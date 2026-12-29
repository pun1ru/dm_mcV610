#include "system_init.h"

#include "Motor.h"
#include "system_instance.h"

/* 七轴臂电机：腰电机 J6248P，J0/J1 J8009P，J2/J3 J4340P，J4/J5/J6 及夹爪 4310P。
 * 电机 ID、反馈 ID、零点、方向、LSB 均为暂定值，实机确认后逐个修改：
 *   - 达妙电机反馈 ID = 0x10 + motor_id（上电前按电机上位机里的 CAN ID 核对）
 *   - LSB 为 0 时驱动按型号填默认暂定范围，最终必须与上位机 PMAX/VMAX/TMAX 一致 */
#define ARM_CAN1_INDEX                SYSTEM_CAN1_INDEX
#define ARM_CAN2_INDEX                SYSTEM_CAN2_INDEX
#define ARM_DM_CONTROL_MODE           MODE_MIT

#define ARM_WAIST_MOTOR_ID            1U
#define ARM_WAIST_FEEDBACK_ID         0x11U
#define ARM_J0_MOTOR_ID               2U
#define ARM_J0_FEEDBACK_ID            0x12U
#define ARM_J1_MOTOR_ID               3U
#define ARM_J1_FEEDBACK_ID            0x13U
#define ARM_J2_MOTOR_ID               4U
#define ARM_J2_FEEDBACK_ID            0x14U
#define ARM_J3_MOTOR_ID               5U
#define ARM_J3_FEEDBACK_ID            0x15U
#define ARM_J4_MOTOR_ID               6U
#define ARM_J4_FEEDBACK_ID            0x16U
#define ARM_J5_MOTOR_ID               7U
#define ARM_J5_FEEDBACK_ID            0x17U
#define ARM_J6_MOTOR_ID               8U
#define ARM_J6_FEEDBACK_ID            0x18U
#define ARM_GRIPPER_MOTOR_ID          9U
#define ARM_GRIPPER_FEEDBACK_ID       0x19U

#define ARM_ZERO_POINT_TBD            0U
/* 方向符号依次：腰 -，J0 -，J1 -，J2~J6 +，夹爪 +；inverse 与 Arm direction 必须同号 */
#define ARM_WAIST_INVERSE             true
#define ARM_J0_INVERSE                true
#define ARM_J1_INVERSE                true
#define ARM_J2_INVERSE                false
#define ARM_J3_INVERSE                false
#define ARM_J4_INVERSE                false
#define ARM_J5_INVERSE                false
#define ARM_J6_INVERSE                false
#define ARM_GRIPPER_INVERSE           false

/* LSB 按电机调试工具当前配置同步：{p_min, p_max, v_min, v_max, kp_min, kp_max,
 * kd_min, kd_max, t_min, t_max}。改电机上位机参数时必须同步这里。 */
static const LSB s_lsbWaist =
    {-12.5536f, 12.5536f, -20.0f, 20.0f, 0.0f, 500.0f, 0.0f, 5.0f, -120.0f, 120.0f};
static const LSB s_lsbJ0 =
    {-3.14159f, 3.14159f, -45.0f, 45.0f, 0.0f, 500.0f, 0.0f, 5.0f, -54.0f, 54.0f};
static const LSB s_lsbJ1 =
    {-3.14159f, 3.14159f, -50.0f, 50.0f, 0.0f, 500.0f, 0.0f, 5.0f, -54.0f, 54.0f};
static const LSB s_lsbJ2 =
    {-3.14159f, 3.14159f, -10.0f, 10.0f, 0.0f, 500.0f, 0.0f, 5.0f, -28.0f, 28.0f};
static const LSB s_lsbJ3 =
    {-3.14159f, 3.14159f, -10.0f, 10.0f, 0.0f, 500.0f, 0.0f, 5.0f, -28.0f, 28.0f};
static const LSB s_lsbJ4 =
    {-3.14159f, 3.14159f, -30.0f, 30.0f, 0.0f, 500.0f, 0.0f, 5.0f, -10.0f, 10.0f};
static const LSB s_lsbJ5 =
    {-3.14159f, 3.14159f, -30.0f, 30.0f, 0.0f, 500.0f, 0.0f, 5.0f, -10.0f, 10.0f};
static const LSB s_lsbJ6 =
    {-12.5664f, 12.5664f, -45.0f, 45.0f, 0.0f, 500.0f, 0.0f, 5.0f, -18.0f, 18.0f};
static const LSB s_lsbGripper =
    {-3.14159f, 3.14159f, -45.0f, 45.0f, 0.0f, 500.0f, 0.0f, 5.0f, -18.0f, 18.0f};

static DMMotorConfig_t Motor_DmConfig(MotorType_t motor_type, uint16_t motor_id,
                                      uint16_t feedback_id, bool inverse, const LSB *lsb)
{
    const DMMotorConfig_t config =
    {
        .motor_type = motor_type,
        .motor_id = motor_id,
        .feedback_id = feedback_id,
        .zero_point = ARM_ZERO_POINT_TBD,
        .inverse = inverse,
        .control_mode = ARM_DM_CONTROL_MODE,
        .lsb = *lsb,
    };
    return config;
}

void Motor_Init(void)
{
    CanInstance_t *can1 = &can_instances[ARM_CAN1_INDEX];
    CanInstance_t *can2 = &can_instances[ARM_CAN2_INDEX];

    /* 腰电机参考 gimbal 拨盘：位置速度模式（CAN ID 0x100+ID，8 字节 float 位置 + float 速度），
     * 使用驱动器原生多圈位置；保护/未使能时任务持续发零位置速度帧取反馈 */
    const DMMotorConfig_t waist =
    {
        .motor_type = DM_6248,
        .motor_id = ARM_WAIST_MOTOR_ID,
        .feedback_id = ARM_WAIST_FEEDBACK_ID,
        .zero_point = ARM_ZERO_POINT_TBD,
        .inverse = ARM_WAIST_INVERSE,
        .control_mode = MODE_POSITION,
        .direct_multi_turn = true,
        .lsb = s_lsbWaist,
    };
    const DMMotorConfig_t j0 = Motor_DmConfig(DM_8009, ARM_J0_MOTOR_ID, ARM_J0_FEEDBACK_ID, ARM_J0_INVERSE, &s_lsbJ0);
    const DMMotorConfig_t j1 = Motor_DmConfig(DM_8009, ARM_J1_MOTOR_ID, ARM_J1_FEEDBACK_ID, ARM_J1_INVERSE, &s_lsbJ1);
    const DMMotorConfig_t j2 = Motor_DmConfig(DM_4340, ARM_J2_MOTOR_ID, ARM_J2_FEEDBACK_ID, ARM_J2_INVERSE, &s_lsbJ2);
    const DMMotorConfig_t j3 = Motor_DmConfig(DM_4340, ARM_J3_MOTOR_ID, ARM_J3_FEEDBACK_ID, ARM_J3_INVERSE, &s_lsbJ3);
    const DMMotorConfig_t j4 = Motor_DmConfig(DM_4310, ARM_J4_MOTOR_ID, ARM_J4_FEEDBACK_ID, ARM_J4_INVERSE, &s_lsbJ4);
    const DMMotorConfig_t j5 = Motor_DmConfig(DM_4310, ARM_J5_MOTOR_ID, ARM_J5_FEEDBACK_ID, ARM_J5_INVERSE, &s_lsbJ5);
    DMMotorConfig_t j6 = Motor_DmConfig(DM_4310, ARM_J6_MOTOR_ID, ARM_J6_FEEDBACK_ID, ARM_J6_INVERSE, &s_lsbJ6);
    j6.direct_multi_turn = true;
    const DMMotorConfig_t gripper = Motor_DmConfig(DM_4310, ARM_GRIPPER_MOTOR_ID, ARM_GRIPPER_FEEDBACK_ID, ARM_GRIPPER_INVERSE, &s_lsbGripper);

    /* CAN2：腰 + J0 + J1；CAN1：J2~J6 + 夹爪（后六个） */
    DMMotor_Init(&armWaistMotor, can2->can, &waist);
    DMMotor_Init(&armJ0Motor, can2->can, &j0);
    DMMotor_Init(&armJ1Motor, can2->can, &j1);
    DMMotor_Init(&armJ2Motor, can1->can, &j2);
    DMMotor_Init(&armJ3Motor, can1->can, &j3);
    DMMotor_Init(&armJ4Motor, can1->can, &j4);
    DMMotor_Init(&armJ5Motor, can1->can, &j5);
    DMMotor_Init(&armJ6Motor, can1->can, &j6);
    DMMotor_Init(&armGripperMotor, can1->can, &gripper);
}
