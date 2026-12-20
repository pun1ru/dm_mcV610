#include "system_init.h"
#include "system_define.h"
#include "system_instance.h"

// 四个 M3508 共用 C620 电流组帧，反馈 ID 由驱动按 0x200 + 拨码 ID 生成。
#define KRAB_RM_TX_ID                 0x200U
#define KRAB_RM_MOTOR_TYPE            RM_C620
#define KRAB_RM_MOTOR_MODE            RM_CURRENT
#define KRAB_RM_CONTROL_MODE          MODE_CURRENT

// 车体前进时原始 RPM 为 + - - +，右侧两轮由 inverse 修正。
// 左前 FL
#define KRAB_FL_MOTOR_ID              1U
#define KRAB_FL_ZERO_POINT            0U
#define KRAB_FL_INVERSE               false
// 右前 FR
#define KRAB_FR_MOTOR_ID              2U
#define KRAB_FR_ZERO_POINT            0U
#define KRAB_FR_INVERSE               true
// 右后 BR
#define KRAB_BR_MOTOR_ID              3U
#define KRAB_BR_ZERO_POINT            0U
#define KRAB_BR_INVERSE               true
// 左后 BL
#define KRAB_BL_MOTOR_ID              4U
#define KRAB_BL_ZERO_POINT            0U
#define KRAB_BL_INVERSE               false

// DM4340 抬腿关节：参考底盘拨码顺序为左前、左后、右后、右前。
// MIT 发送使用电机 CAN_ID，反馈使用各自的 MST_ID。
#define KRAB_JOINT_MODEL              DM_4340
#define KRAB_JOINT_MODE               MODE_MIT
#define KRAB_JOINT_ZERO_POINT         32768U  // ±3.1415926 rad 编码中点，未做机械标定
// 原工程 cfg_Robot.h 的 Lift 索引 + 1，不要套用轮电机的顺序。
#define KRAB_FL_JOINT_ID              0x01U
#define KRAB_FL_JOINT_FEEDBACK_ID     0x11U
#define KRAB_BL_JOINT_ID              0x02U
#define KRAB_BL_JOINT_FEEDBACK_ID     0x12U
#define KRAB_BR_JOINT_ID              0x03U
#define KRAB_BR_JOINT_FEEDBACK_ID     0x13U
#define KRAB_FR_JOINT_ID              0x04U
#define KRAB_FR_JOINT_FEEDBACK_ID     0x14U

// 四个 DM4340 共用达妙上位机的 PMAX、VMAX、TMAX。
static const LSB krabJointLsb = {
    -3.1415926f, 3.1415926f, -10.0f, 10.0f,
    0.0f, 500.0f, 0.0f, 5.0f,
    -28.0f, 28.0f,
};

static RMMotorGroup_t wheelGroup;

static void Motor_KrabJointInit(void)
{
    static const struct { uint16_t motor_id, feedback_id; } ids[KRAB_WHEEL_COUNT] = {
        [KRAB_FL] = {KRAB_FL_JOINT_ID, KRAB_FL_JOINT_FEEDBACK_ID},
        [KRAB_FR] = {KRAB_FR_JOINT_ID, KRAB_FR_JOINT_FEEDBACK_ID},
        [KRAB_BR] = {KRAB_BR_JOINT_ID, KRAB_BR_JOINT_FEEDBACK_ID},
        [KRAB_BL] = {KRAB_BL_JOINT_ID, KRAB_BL_JOINT_FEEDBACK_ID},
    };
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        const DMMotorConfig_t joint = {
            .motor_type = KRAB_JOINT_MODEL,
            .motor_id = ids[i].motor_id,
            .feedback_id = ids[i].feedback_id,
            .zero_point = KRAB_JOINT_ZERO_POINT,
            .control_mode = KRAB_JOINT_MODE,
            .lsb = krabJointLsb,
        };
        DMMotor_Init(&krabJointMotors[i], krabPeriph.joint_can->can, &joint);
    }
}

static RMMotorConfig_t Motor_RmConfig(uint8_t motor_id, uint16_t zero_point, bool inverse)
{
    return (RMMotorConfig_t){
        .motor_type = KRAB_RM_MOTOR_TYPE,
        .mode = KRAB_RM_MOTOR_MODE,
        .motor_id = motor_id,
        .zero_point = zero_point,
        .inverse = inverse,
        .control_mode = KRAB_RM_CONTROL_MODE,
    };
}

void Motor_Init(void)
{
    const RMMotorConfig_t config[KRAB_WHEEL_COUNT] = {
        [KRAB_FL] = Motor_RmConfig(KRAB_FL_MOTOR_ID, KRAB_FL_ZERO_POINT, KRAB_FL_INVERSE),
        [KRAB_FR] = Motor_RmConfig(KRAB_FR_MOTOR_ID, KRAB_FR_ZERO_POINT, KRAB_FR_INVERSE),
        [KRAB_BR] = Motor_RmConfig(KRAB_BR_MOTOR_ID, KRAB_BR_ZERO_POINT, KRAB_BR_INVERSE),
        [KRAB_BL] = Motor_RmConfig(KRAB_BL_MOTOR_ID, KRAB_BL_ZERO_POINT, KRAB_BL_INVERSE),
    };
    RMMotorGroup_Init(&wheelGroup, krabPeriph.can->can, KRAB_RM_TX_ID);
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i)
        RMMotor_Init(&krabWheelMotors[i], &wheelGroup, &config[i]);
    Motor_KrabJointInit();
}
