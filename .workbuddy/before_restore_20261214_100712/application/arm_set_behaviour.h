#ifndef ARM_SET_BEHAVIOUR_H
#define ARM_SET_BEHAVIOUR_H
#include "pid.h"
#include "main.h"
#include "struct_typedef.h"
#include "DMMotor.h"
#include "DJIMotor.h"
#include "remote_control.h"
#include "arm_control.h"

#define RC_DEADBAND  10
#define MOTOR_DISTANCE_TO_CENTER  0.3f  // 保留原底盘共用参数

/* 保留旧模式编号，便于原 UI 和 Watch 识别。INIT 和 ENCONDE 不再作为启动入口。 */
typedef enum
{
    ARM_MOTOR_RAW = 0, //电机原始值控制
    ARM_MOTOR_INIT,
    ARM_MOTOR_ENCONDE, //电机编码值角度控制
    ARM_MOTOR_CONTROL,
} Arm_motor_mode_e;


typedef enum
{
    ARM_ZERO_FORCE = 0,    // 机械臂无力
    ARM_INIT_ANGLE,        // 旧初始模式，保留编号
    ARM_RELATIVE_ANGLE,    // 旧摇杆模式，保留编号
    ARM_CUSTOM_ANGLE       // 主手绝对角模式
} arm_behaviour_e;
extern arm_behaviour_e arm_behaviour;

typedef enum
{
    JIAZHUA_CLOSE = 0,  // 关闭
    JIAZHUA_OPEN  = 1,  // 打开
    JIAZHUA_INIT  = 2   // 初始化
} Jiazhua_State_e;

/* 保留常用 Watch 字段。未授权时 given_current 仅表示上一次计算结果。 */
typedef struct
{
    const DMMotor_measure_t *arm_motor_measure;
    Arm_motor_mode_e arm_motor_mode;
    fp32 offset_rad;
    fp32 max_relative_angle, min_relative_angle;
    fp32 relative_angle, relative_angle_set;  // 实测关节角、限速后目标 (rad)
    fp32 motor_gyro;                         // 输出轴角速度 (rad/s)
    fp32 current_set, given_current;          // 方向变换后的位置、最终 MIT 位置 (rad)
} DM_Motor_t;

typedef struct
{
    const RC_ctrl_t *Arm_rc_ctrl;
    const ARM_ctrl_t *arm_ctrl;
    DM_Motor_t arm_motor;
    DM_Motor_t arm_j1_motor, arm_j2_motor, arm_j3_motor, arm_j4_motor;
    DM_Motor_t arm_jiazhua_motor;
} arm_control_t;

typedef struct
{
    fp32 joint1_angle, joint2_angle, joint3_angle, joint4_angle;
    fp32 JIAzhuan_set_angle;
} Joint_angle;

typedef enum
{
    ARM_REQUEST_STOP, ARM_REQUEST_RESET, ARM_REQUEST_MIDDLE, ARM_REQUEST_CUSTOM
} arm_request_e;

extern Joint_angle joint_angle_set;
void get_arm_control_data(const arm_snapshot_t *hand, fp32 target[4]);
arm_request_e Arm_behaviour_set(const RC_ctrl_t *rc);
uint8_t Arm_sticks_centered(const RC_ctrl_t *rc);
void Arm_behaviour_mode_set(arm_control_t *arm, arm_behaviour_e mode);
#endif
