#ifndef ARM_SAFE_H
#define ARM_SAFE_H
#include "Arm_task.h"

/* 任务内部使用。数组下标从 0 开始，arm_diag.joint 和电机号从 1 开始。 */
enum { ARM_J1, ARM_J2, ARM_J3, ARM_J4, CLAW, MOTOR_NUM };
#define JOINT_NUM  4U

typedef struct
{
    uint8_t id;
    int8_t dir;
    fp32 offset, min, max;
    fp32 kp, kd;
} arm_param_t;

extern const arm_param_t arm_param[MOTOR_NUM];

void arm_follow_absolute(DM_Motor_t *arm_motor, fp32 ctrl_angle, fp32 low, fp32 high);
void arm_safe_init(void);
void arm_set_mode(void);
void arm_safe_read_feedback(void);
uint8_t arm_mode_change_control_transit(void);
uint8_t DM_joint_relative_angle_limit(uint8_t i);
#if !ARM_MASTER_ONLY
uint8_t arm_gripper_active(void);
#endif
void arm_can_send(void);
void arm_safe_poll(void);
#endif
