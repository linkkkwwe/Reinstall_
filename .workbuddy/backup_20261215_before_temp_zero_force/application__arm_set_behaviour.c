#include "arm_set_behaviour.h"
#include "math.h"
#include "user_lib.h"
#include "Arm_task.h"
#include "remote_control.h"
/**
  * @brief          遥控器的死区判断，
  * @param          输入的遥控器值
  * @param          输出的死区处理后遥控器值
  * @param          死区值
  */
#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }
static void Arm_no_force(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4);
static void Arm_relative_control(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4, arm_control_t *arm_control_set);
static void Arm_custom_control(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4, arm_control_t *arm_control_set);

arm_behaviour_e arm_behaviour = ARM_ZERO_FORCE;

void Arm_behaviour_mode_set(arm_control_t *arm_set_mode)
{
    if (arm_set_mode == NULL) return;
    Arm_behaviour_set(arm_set_mode);

    switch (arm_behaviour)
    {
        case ARM_ZERO_FORCE:
            arm_set_mode->arm_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j1_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j2_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j3_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j4_motor.arm_motor_mode = ARM_MOTOR_RAW;
            break;
        case ARM_INIT_ANGLE:
            arm_set_mode->arm_motor.arm_motor_mode = ARM_MOTOR_INIT;
            arm_set_mode->arm_j1_motor.arm_motor_mode = ARM_MOTOR_INIT;
            arm_set_mode->arm_j2_motor.arm_motor_mode = ARM_MOTOR_INIT;
            arm_set_mode->arm_j3_motor.arm_motor_mode = ARM_MOTOR_INIT;
            arm_set_mode->arm_j4_motor.arm_motor_mode = ARM_MOTOR_INIT;
            break;
        case ARM_RELATIVE_ANGLE:
            arm_set_mode->arm_motor.arm_motor_mode = ARM_MOTOR_ENCONDE;
            arm_set_mode->arm_j1_motor.arm_motor_mode = ARM_MOTOR_ENCONDE;
            arm_set_mode->arm_j2_motor.arm_motor_mode = ARM_MOTOR_ENCONDE;
            arm_set_mode->arm_j3_motor.arm_motor_mode = ARM_MOTOR_ENCONDE;
            arm_set_mode->arm_j4_motor.arm_motor_mode = ARM_MOTOR_ENCONDE;
            break;
        case ARM_CUSTOM_ANGLE:
            arm_set_mode->arm_motor.arm_motor_mode = ARM_MOTOR_CONTROL;
            arm_set_mode->arm_j1_motor.arm_motor_mode = ARM_MOTOR_CONTROL;
            arm_set_mode->arm_j2_motor.arm_motor_mode = ARM_MOTOR_CONTROL;
            arm_set_mode->arm_j3_motor.arm_motor_mode = ARM_MOTOR_CONTROL;
            arm_set_mode->arm_j4_motor.arm_motor_mode = ARM_MOTOR_CONTROL;
            break;
        default:
            arm_set_mode->arm_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j1_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j2_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j3_motor.arm_motor_mode = ARM_MOTOR_RAW;
            arm_set_mode->arm_j4_motor.arm_motor_mode = ARM_MOTOR_RAW;
            break;
    }
}

void Arm_behaviour_set(arm_control_t *arm_set_struct)
{
    if (arm_set_struct == NULL || arm_set_struct->Arm_rc_ctrl == NULL) return;

    static bool_t first_init = 1;
    if (first_init)
    {
        /* 2026-12-10 默认改为自定义控制器模式（零点与限位已按实测标定）；
           无串口数据时目标=0，机械臂停在零点附近；要无力可在 Watch 里改 arm_behaviour */
        arm_behaviour = ARM_RELATIVE_ANGLE;
        first_init = 0;
    }

    uint16_t key = arm_set_struct->Arm_rc_ctrl->key.v;
    char sw1 = arm_set_struct->Arm_rc_ctrl->rc.s[0];   // 左拨杆
    char sw2 = arm_set_struct->Arm_rc_ctrl->rc.s[1];   // 右拨杆

    // 左右拨杆分工：
    //   s[0]（左）：上=遥控累加，下=回初始姿态
    //   s[1]（右）：上=自定义控制器，下=无力（急停档）
    // 其余档位（中位/未识别）不清掉当前模式，保持上一次的选择。
    // 注：DT7 手册附录与它自己的帧结构表对 s1/s2 的位定义相互矛盾，
    //     若实测拨反了，把下面 sw1 / sw2 对调即可。
    if (sw2 == RC_SW_UP)
        arm_behaviour =  ARM_CUSTOM_ANGLE;
    else if (sw2 == RC_SW_DOWN)
        arm_behaviour = ARM_ZERO_FORCE;
    else if (sw1 == RC_SW_UP)
        arm_behaviour = ARM_RELATIVE_ANGLE;
    else if (sw1 == RC_SW_DOWN)
        arm_behaviour = ARM_INIT_ANGLE;

    // 按键/自定义键：触发式，按下即切换并保持（优先级高于拨杆）
    if (key & KEY_PRESSED_OFFSET_B || arm_set_struct->Arm_rc_ctrl->custom_l)
        arm_behaviour = ARM_ZERO_FORCE;
    else if (key & KEY_PRESSED_OFFSET_R)
        arm_behaviour = ARM_INIT_ANGLE;
    else if (key & KEY_PRESSED_OFFSET_X || arm_set_struct->Arm_rc_ctrl->custom_r)
        arm_behaviour = ARM_RELATIVE_ANGLE;
    else if (key & KEY_PRESSED_OFFSET_Z)
        arm_behaviour = ARM_CUSTOM_ANGLE;
}

void Arm_behaviour_control_set(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4, arm_control_t *arm_behaviour_set_control)
{
    if (arm_behaviour_set_control == NULL) return;

    switch (arm_behaviour)
    {
        case ARM_ZERO_FORCE:
            Arm_no_force(j1, j2, j3, j4);
            break;
        case ARM_INIT_ANGLE:
        case ARM_RELATIVE_ANGLE:
            Arm_relative_control(j1, j2, j3, j4, arm_behaviour_set_control);
            break;
        case ARM_CUSTOM_ANGLE:
            Arm_custom_control(j1, j2, j3, j4, arm_behaviour_set_control);
            break;
        default:
            Arm_no_force(j1, j2, j3, j4);
            break;
    }
}

static void Arm_no_force(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4)
{
    *j1 = 0.0f; *j2 = 0.0f; *j3 = 0.0f; *j4 = 0.0f;
}

static void Arm_relative_control(fp32 *j1,fp32 *j2,fp32 *j3,fp32 *j4,arm_control_t *arm_control_set)
{
    // 四个关节各取一个遥控器通道，通道号见 arm_set_behaviour.h
    int16_t joint1_channel = 0, joint2_channel = 0, joint3_channel = 0, joint4_channel = 0;

    // 只做死区处理，不叠加任何固定值
    rc_deadband_limit(arm_control_set->Arm_rc_ctrl->rc.ch[Joint1_CHANNEL], joint1_channel, RC_DEADBAND);
    rc_deadband_limit(arm_control_set->Arm_rc_ctrl->rc.ch[Joint2_CHANNEL], joint2_channel, RC_DEADBAND);
    rc_deadband_limit(arm_control_set->Arm_rc_ctrl->rc.ch[Joint3_CHANNEL], joint3_channel, RC_DEADBAND);
    rc_deadband_limit(arm_control_set->Arm_rc_ctrl->rc.ch[Joint4_CHANNEL], joint4_channel, RC_DEADBAND);

    // 控制量 = 遥控器通道值 × 灵敏度（纯增量，无初始值）
    *j1 = (fp32)joint1_channel * Joint1_RC_SEN;
    *j2 = (fp32)joint2_channel * Joint2_RC_SEN;
    *j3 = (fp32)joint3_channel * Joint3_RC_SEN;
    *j4 = (fp32)joint4_channel * Joint4_RC_SEN;
}

static void Arm_custom_control(fp32 *j1, fp32 *j2, fp32 *j3, fp32 *j4, arm_control_t *arm_control_set)
{
    *j1 = 0.0f; *j2 = 0.0f; *j3 = 0.0f; *j4 = 0.0f;
}
