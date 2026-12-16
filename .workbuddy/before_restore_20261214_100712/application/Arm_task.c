#include "Arm_task.h"
#include "arm_safe.h"
#include "cmsis_os.h"
#include "jiazhua_State.h"

arm_control_t arm_control;

/* 装机标定和跟随参数。每一行是一台电机。
 * TURN 是实臂方向，主手接线和方向在 arm_set_behaviour.c 中修改。
 * 控制器上电或插线时均不重设零点。 */
#define ARM_DIR(turn)  ((turn) ? 1 : -1)
#define JOINT1_CONTORL_KP  15.0f
#define JOINT1_CONTORL_KD   0.8f
#define JOINT2_CONTORL_KP  10.0f
#define JOINT2_CONTORL_KD   1.2f
#define JOINT3_CONTORL_KP  10.0f
#define JOINT3_CONTORL_KD   1.0f
#define JOINT4_CONTORL_KP  12.0f
#define JOINT4_CONTORL_KD   1.0f

const arm_param_t arm_param[MOTOR_NUM] =
{
    /* CAN号               方向                  零点(rad)       最小角           最大角          KP                 KD */
    {CAN_joint1_MOTOR_ID, ARM_DIR(JOINT1_TURN), -0.0036239624f, JOINT1_MIN_RAD, JOINT1_MAX_RAD, JOINT1_CONTORL_KP, JOINT1_CONTORL_KD},
    {CAN_joint2_MOTOR_ID, ARM_DIR(JOINT2_TURN),  0.304989815f,  JOINT2_MIN_RAD, JOINT2_MAX_RAD, JOINT2_CONTORL_KP, JOINT2_CONTORL_KD},
    {CAN_joint3_MOTOR_ID, ARM_DIR(JOINT3_TURN), -0.976768494f,  JOINT3_MIN_RAD, JOINT3_MAX_RAD, JOINT3_CONTORL_KP, JOINT3_CONTORL_KD},
    {CAN_joint4_MOTOR_ID, ARM_DIR(JOINT4_TURN), -1.70195293f,   JOINT4_MIN_RAD, JOINT4_MAX_RAD, JOINT4_CONTORL_KP, JOINT4_CONTORL_KD},
    {CAN_jiazhua_MOTOR_ID, 1, 0.0f, GRIPPER_MIN_ANGLE, GRIPPER_MAX_ANGLE, JIAZHUA_DM4310_KP, JIAZHUA_DM4310_KD}
};

static void arm_init(void)
{
    /* 只请求失能，绑定反馈并装入上面的标定。没有延时使能、初始化跑零。 */
    arm_safe_init();
}

/* 电机绝对位置 pos -> 实臂相对角。J3 的实臂方向为负，发指令时也要取负。 */
static void DM_joint_feedback_update(DM_Motor_t *joint, const arm_param_t *p)
{
    joint->relative_angle = p->dir * (joint->arm_motor_measure->pos - p->offset);
    joint->motor_gyro = p->dir * joint->arm_motor_measure->vel;
}

static void Arm_feedback_update(arm_control_t *arm)
{
    arm_safe_read_feedback();
#if ARM_USE_WAIST
    DM_joint_feedback_update(&arm->arm_j1_motor, &arm_param[ARM_J1]);
#endif
    DM_joint_feedback_update(&arm->arm_j2_motor, &arm_param[ARM_J2]);
    DM_joint_feedback_update(&arm->arm_j3_motor, &arm_param[ARM_J3]);
    DM_joint_feedback_update(&arm->arm_j4_motor, &arm_param[ARM_J4]);
#if !ARM_MASTER_ONLY
    DM_joint_feedback_update(&arm->arm_jiazhua_motor, &arm_param[CLAW]);
#endif
}

/* 沿用原版 DM_joint_relative_angle_limit 的 CUSTOM 绝对角跟随。
 * 每轴独立取主手目标，先夹在本轴允许区间，再从上次指令限速逼近。
 * 首帧由 arm_enter_hold 装入实际位置，禁止用主手零点覆盖起步位置。 */
void arm_follow_absolute(DM_Motor_t *arm_motor, fp32 ctrl_angle, fp32 low, fp32 high)
{
    fp32 new_target_angle = ctrl_angle;
    if (new_target_angle > high)
        new_target_angle = high;
    else if (new_target_angle < low)
        new_target_angle = low;

    if (new_target_angle > arm_motor->relative_angle_set + ARM_TARGET_STEP)
        new_target_angle = arm_motor->relative_angle_set + ARM_TARGET_STEP;
    else if (new_target_angle < arm_motor->relative_angle_set - ARM_TARGET_STEP)
        new_target_angle = arm_motor->relative_angle_set - ARM_TARGET_STEP;

    arm_motor->relative_angle_set = new_target_angle;
}

/* 主手给的绝对角 -> 限速后的 relative_angle_set。任何一轴异常都停止本轮。 */
static uint8_t arm_set_control(void)
{
#if ARM_USE_WAIST
    if (!DM_joint_relative_angle_limit(ARM_J1)) return 0U;
#endif
    if (!DM_joint_relative_angle_limit(ARM_J2)) return 0U;  // 主手 2
    if (!DM_joint_relative_angle_limit(ARM_J3)) return 0U;  // 主手 1
    if (!DM_joint_relative_angle_limit(ARM_J4)) return 0U;  // 主手 3
#if !ARM_MASTER_ONLY
    if (arm_gripper_active() && !DM_joint_relative_angle_limit(CLAW)) return 0U;
#endif
    return 1U;
}

/* 保留原 Watch 名称。given_current 在 MIT 位置模式下是位置(rad)，不是电流。 */
static void DM_joint_relative_angle_control(DM_Motor_t *joint, const arm_param_t *p)
{
    joint->current_set = p->dir * joint->relative_angle_set;
    joint->given_current = joint->current_set + p->offset;
}

static void arm_control_loop(arm_control_t *arm)
{
#if ARM_USE_WAIST
    DM_joint_relative_angle_control(&arm->arm_j1_motor, &arm_param[ARM_J1]);
#endif
    DM_joint_relative_angle_control(&arm->arm_j2_motor, &arm_param[ARM_J2]);
    DM_joint_relative_angle_control(&arm->arm_j3_motor, &arm_param[ARM_J3]);
    DM_joint_relative_angle_control(&arm->arm_j4_motor, &arm_param[ARM_J4]);
#if !ARM_MASTER_ONLY
    if (arm_gripper_active())
        DM_joint_relative_angle_control(&arm->arm_jiazhua_motor, &arm_param[CLAW]);
#endif
}

/* 一次循环只读一批主手和 CAN 数据。先更新反馈，再允许切换模式，
 * 否则首帧可能用上周期的角度，甚至用到上电默认值 0。 */
static void arm_process(void)
{
    arm_set_mode();                         // 读主手、遥控器，判断请求
    Arm_feedback_update(&arm_control);      // 更新实臂位置
    if (arm_mode_change_control_transit())  // 检查对齐、授权、故障和使能应答
    {
        if (arm_set_control())              // 保持或限速跟随
        {
            arm_control_loop(&arm_control); // 换算电机位置
            arm_can_send();                 // 全轴复核后发 CAN，前馈为零
        }
    }
    arm_safe_poll();                        // 未授权时仍需读反馈和检查失能
}

void arm_task(void const *pvParameters)
{
    (void)pvParameters;
    arm_init();
    while (1)
    {
        arm_process();
        vTaskDelay(pdMS_TO_TICKS(ARM_CONTROL_TIME_MS));
    }
}
