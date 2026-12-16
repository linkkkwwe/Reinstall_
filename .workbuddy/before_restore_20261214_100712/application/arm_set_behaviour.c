#include "Arm_task.h"

arm_behaviour_e arm_behaviour = ARM_ZERO_FORCE;
Joint_angle joint_angle_set;

/* 主手发送的是已经扣过主手标定零位的有符号计数，4096 格/圈。
 * 保留原交叉接线及 J3 取反。不要截成 12 位，也不要把上电首帧当零点。 */
#define MOTOR_ECD_TO_RAD  (2.0f * PI / 4096.0f)
#define JOINT1_DIR    1
#define JOINT2_DIR    1
#define JOINT3_DIR   -1
#define JOINT4_DIR    1
/* 主手第 3 路在这次选定的零位时约为 2350 格。固定标定，重连不归零。 */
#define JOINT4_HAND_ZERO_ECD  2350

void get_arm_control_data(const arm_snapshot_t *hand, fp32 target[4])
{
#if ARM_USE_WAIST
    target[0] = joint_angle_set.joint1_angle = JOINT1_DIR * hand->raw[3] * MOTOR_ECD_TO_RAD;
#else
    /* 未接的主手 4 仍有占位数据。J1 仅占位，控制任务跳过，CAN 禁止出力。 */
    target[0] = joint_angle_set.joint1_angle = 0.0f;
#endif
    target[1] = joint_angle_set.joint2_angle = JOINT2_DIR * hand->raw[1] * MOTOR_ECD_TO_RAD;
    target[2] = joint_angle_set.joint3_angle = JOINT3_DIR * hand->raw[0] * MOTOR_ECD_TO_RAD;
    target[3] = joint_angle_set.joint4_angle = JOINT4_DIR * ((int32_t)hand->raw[2] - JOINT4_HAND_ZERO_ECD) * MOTOR_ECD_TO_RAD;
}

/* 这里只给出授权请求，不写任何电机目标。主手协议没有遥控接管命令，
 * 因此本版仅开放绝对跟随。B、自定义左键和暂停键无条件优先停机。 */
arm_request_e Arm_behaviour_set(const RC_ctrl_t *rc)
{
    if ((rc->key.v & KEY_PRESSED_OFFSET_B) || rc->custom_l || rc->pause_btn ||
        rc->rc.s[0] != RC_SW_MID)
        return ARM_REQUEST_STOP;

    if (rc->rc.s[1] == RC_SW_DOWN) return ARM_REQUEST_RESET;
    if (rc->rc.s[1] == RC_SW_MID)  return ARM_REQUEST_MIDDLE;
    if (rc->rc.s[1] == RC_SW_UP)   return ARM_REQUEST_CUSTOM;
    return ARM_REQUEST_STOP;
}

uint8_t Arm_sticks_centered(const RC_ctrl_t *rc)
{
    uint8_t i;
    for (i = 0; i < 4; i++)
    {
        if (rc->rc.ch[i] > RC_DEADBAND || rc->rc.ch[i] < -RC_DEADBAND)
            return 0U;
    }
    return rc->key.v == 0U && !rc->custom_r;
}

/* 只镜像已获准的实际模式，供原 UI 和 Watch 使用。 */
void Arm_behaviour_mode_set(arm_control_t *arm, arm_behaviour_e mode)
{
    Arm_motor_mode_e motor_mode = (mode == ARM_CUSTOM_ANGLE) ? ARM_MOTOR_CONTROL : ARM_MOTOR_RAW;
    arm_behaviour = mode;
    arm->arm_motor.arm_motor_mode = motor_mode;
    arm->arm_j1_motor.arm_motor_mode = ARM_USE_WAIST ? motor_mode : ARM_MOTOR_RAW;
    arm->arm_j2_motor.arm_motor_mode = motor_mode;
    arm->arm_j3_motor.arm_motor_mode = motor_mode;
    arm->arm_j4_motor.arm_motor_mode = motor_mode;
}
