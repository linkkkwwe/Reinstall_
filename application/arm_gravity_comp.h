#ifndef ARM_GRAVITY_COMP_H
#define ARM_GRAVITY_COMP_H

#include <stdint.h>

typedef struct
{
    float angle_rad;       /* 校正了零位和方向的实测相对角，单位 rad。 */
    float min_angle_rad;   /* 同一角度坐标系下的软件下限，单位 rad。 */
    float max_angle_rad;   /* 同一角度坐标系下的软件上限，单位 rad。 */
    int8_t motor_direction;  /* 正电机力矩使相对角增大填 +1，减小填 -1。 */
} ArmGravityJoint;

typedef struct
{
    float j2_nm; /* J2 电机坐标系的附加力矩，单位 N·m。 */
    float j3_nm; /* J3 电机坐标系的附加力矩，单位 N·m。 */
} ArmGravityTorque;

/* Keil Watch 开关。写 1 请求补偿，写 0 请求平滑退回零。 */
extern volatile uint32_t ARM_GRAVITY_ENABLE;
/* PB13 人工确认负载。requested 是请求，ratio 是已应用的系数。 */
typedef struct {
    uint32_t requested, ready, contact, rejected, last_grip_ms;
    float ratio, j2_ff, j3_ff;
} ArmLoadDiag;
extern volatile ArmLoadDiag arm_load;

/* 退出跟随模式或反馈异常时清零。now_ms 使用 HAL 毫秒计数。 */
void ArmGravity_Reset(uint32_t now_ms);
/*
 * 自定义控制每周期调用一次。j2、j3 提供当前反馈和软件限位。
 * controller_online 表示手持端收到过有效帧且未超时。
 * feedback_ready 表示 J2、J3 状态正常且反馈未超时。
 * now_ms 使用 HAL 毫秒计数。返回值已经过限幅、限斜率和限位保护。
 */
ArmGravityTorque ArmGravity_Update(const ArmGravityJoint *j2, const ArmGravityJoint *j3,
                                   uint8_t controller_online, uint8_t feedback_ready,
                                   uint32_t now_ms);

#endif
