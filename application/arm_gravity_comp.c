#include "arm_gravity_comp.h"
#include <math.h>

/*
 * 用 J2 肩关节和 J3 肘关节的实测角度计算重力前馈。
 * 模型近似把大臂、小臂和负载看成在同一平面内运动。
 * 返回的补偿力矩采用电机坐标系，由机械臂任务叠加到 MIT 力矩前馈。
 */
/* Keil Watch 开关。写 1 请求开启，写 0 后在反馈正常时沿斜坡退出。 */
volatile uint32_t ARM_GRAVITY_ENABLE = 1U;

/*
 * 修改参数前将开关写 0，等补偿退到零。关闭补偿不会关闭位置环。
 * 幅值有正负号，单位 N·m。相位以固定编码器零位为基准，单位 rad。
 * 当输入角等于相位时，对应项的力矩等于负的幅值。
 * 2026-12-18 六组静态样本拟合，默认关闭。实际输出受下方每轴限幅约束。
 */
volatile float GRAV_A_J2      = 2.492756f; /* 大臂重量在 J2 上的补偿幅值。 */
volatile float GRAV_PHI_J2    = -0.438697f; /* 大臂项相位，作用于 J2 相对角。 */
volatile float GRAV_A_J23     = -2.174935f; /* 小臂及末端负载在 J2 上的补偿幅值。 */
volatile float GRAV_PHI_J23   = -0.851264f; /* 小臂项在 J2 上的相位，作用于小臂合成角。 */
volatile float GRAV_A_J3      = 1.160198f; /* 小臂及末端负载在 J3 上的补偿幅值。 */
volatile float GRAV_PHI_J3    = -0.851264f; /* 小臂项在 J3 上的相位，作用于小臂合成角。 */
volatile float GRAV_ELBOW_DIR = 1.0f; /* 小臂合成角的方向系数，只接受 +1 或 -1。 */

#define MAX_COMP_NM        1.0f  /* 每轴的新增补偿上限，单位 N·m。 */
#define SLEW_NM_PER_MS     0.0005f /* 常规力矩变化上限，等于 0.5 N·m/s。 */
#define MAX_STEP_MS        2U    /* 任务延迟后每次最多按 2 ms 计算步长，避免追赶式跳变。 */
#define LIMIT_TAPER_RAD    0.10f /* 距软件限位 0.10 rad 内收紧朝限位的力矩上限。 */

static ArmGravityTorque output; /* 上次返回的力矩，供本次限斜率使用。 */
static uint32_t last_update_ms; /* 上次更新或清零时的 HAL 毫秒计数。 */

static float clamp(float value, float low, float high)
{
    if (value < low)
        return low;
    if (value > high)
        return high;
    return value;
}

static float limit_torque(const ArmGravityJoint *joint, float torque_nm)
{
    /*
     * 把电机力矩正负换算为关节角增减方向，再选择对应一侧的软件限位。
     * 按距该限位的角度线性缩小允许上限。到达或越过限位时，朝限位的补偿为零。
     * 背离该限位的力矩用另一侧判断。过渡区内低于上限的力矩保留原值。
     */
    const float distance_rad = torque_nm * joint->motor_direction > 0.0f
        ? joint->max_angle_rad - joint->angle_rad
        : joint->angle_rad - joint->min_angle_rad;
    const float limit_nm = MAX_COMP_NM * clamp(distance_rad / LIMIT_TAPER_RAD, 0.0f, 1.0f);
    return clamp(torque_nm, -limit_nm, limit_nm);
}

void ArmGravity_Reset(uint32_t now_ms)
{
    /* 立即清除补偿及斜坡历史。再次开启时由零开始。 */
    output.j2_nm = 0.0f;
    output.j3_nm = 0.0f;
    last_update_ms = now_ms;
}

ArmGravityTorque ArmGravity_Update(const ArmGravityJoint *j2, const ArmGravityJoint *j3,
                                   uint8_t controller_online, uint8_t feedback_ready,
                                   uint32_t now_ms)
{
    /* 关闭开关或手持端掉线时，目标为零，正常反馈下按斜坡回零。 */
    float target_j2 = 0.0f;
    float target_j3 = 0.0f;
    /* 无符号时间差允许 HAL 毫秒计数自然回绕。 */
    uint32_t elapsed_ms = now_ms - last_update_ms;

    /* 两轴反馈共同决定小臂姿态。任一反馈不可用时立即清零两轴补偿。 */
    if (!feedback_ready || !isfinite(j2->angle_rad) || !isfinite(j3->angle_rad))
    {
        ArmGravity_Reset(now_ms);
        return output;
    }

    if (ARM_GRAVITY_ENABLE == 1U && controller_online)
    {
        /* 本周期各读一次 Watch 参数。联调多项参数前先关闭补偿。 */
        const float elbow_dir = GRAV_ELBOW_DIR;
        const float phi_j2 = GRAV_PHI_J2;
        const float phi_j23 = GRAV_PHI_J23;
        const float phi_j3 = GRAV_PHI_J3;
        const float a_j2 = GRAV_A_J2;
        const float a_j23 = GRAV_A_J23;
        const float a_j3 = GRAV_A_J3;
        /* 大臂姿态叠加有符号的肘部折角。相对水平的固定偏移由相位吸收。 */
        const float forearm_rad = j2->angle_rad + elbow_dir * j3->angle_rad;

        /* 拒绝无效方向以及 NaN、无穷大等参数。 */
        if ((elbow_dir != 1.0f && elbow_dir != -1.0f) ||
            !isfinite(phi_j2) || !isfinite(phi_j23) || !isfinite(phi_j3) ||
            !isfinite(a_j2) || !isfinite(a_j23) || !isfinite(a_j3))
        {
            ArmGravity_Reset(now_ms);
            return output;
        }

        /*
         * 肩关节承担大臂项和小臂项之和，肘关节承担小臂项。
         * 公式中带负号，幅值的正负应按实机电机的支撑方向标定。
         */
        target_j2 = -a_j2 * cosf(j2->angle_rad - phi_j2)
                    -a_j23 * cosf(forearm_rad - phi_j23);
        target_j3 = -a_j3 * cosf(forearm_rad - phi_j3);
        if (!isfinite(target_j2) || !isfinite(target_j3))
        {
            ArmGravity_Reset(now_ms);
            return output;
        }
        /* 限制的是重力补偿目标。整个 MIT 输出还包含位置、速度反馈作用。 */
        target_j2 = clamp(target_j2, -MAX_COMP_NM, MAX_COMP_NM);
        target_j3 = clamp(target_j3, -MAX_COMP_NM, MAX_COMP_NM);
    }

    if (elapsed_ms > MAX_STEP_MS)
        elapsed_ms = MAX_STEP_MS;
    last_update_ms = now_ms;

    /*
     * 用上次输出做起点限制变化量，随后按当前角度再次限制朝限位的力矩。
     * 限位保护优先，因此临近限位时减小力矩的速度可超过常规斜率。
     */
    const float step_nm = SLEW_NM_PER_MS * (float)elapsed_ms;
    output.j2_nm = limit_torque(j2, output.j2_nm + clamp(target_j2 - output.j2_nm, -step_nm, step_nm));
    output.j3_nm = limit_torque(j3, output.j3_nm + clamp(target_j3 - output.j3_nm, -step_nm, step_nm));
    return output;
}
