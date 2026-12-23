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
 * 2026-12-18 六组静态样本拟合，默认开启。实际输出受下方每轴限幅约束。
 */
volatile float GRAV_A_J2      = 2.492756f; /* 大臂重量在 J2 上的补偿幅值。 */
volatile float GRAV_PHI_J2    = -0.438697f; /* 大臂项相位，作用于 J2 相对角。 */
volatile float GRAV_A_J23     = -2.174935f; /* 小臂及末端负载在 J2 上的补偿幅值。 */
volatile float GRAV_PHI_J23   = -0.851264f; /* 小臂项在 J2 上的相位，作用于小臂合成角。 */
volatile float GRAV_A_J3      = 1.160198f; /* 小臂及末端负载在 J3 上的补偿幅值。 */
volatile float GRAV_PHI_J3    = -0.851264f; /* 小臂项在 J3 上的相位，作用于小臂合成角。 */
volatile float GRAV_ELBOW_DIR = 1.0f; /* 小臂合成角的方向系数，只接受 +1 或 -1。 */

/* 六组静态姿态的模型峰值为肩 3.112904、肘 1.160155 N·m，向上取到 0.01 N·m。
   保持原加力速率。快速换姿时先卸掉旧方向的补偿，再向新方向加力。 */
#define J2_MAX_COMP_NM      3.12f
#define J3_MAX_COMP_NM      1.17f
#define J2_RISE_NM_PER_MS   0.002f
#define J3_RISE_NM_PER_MS   0.001f
#define RELEASE_RATIO       3.0f  /* 减力的速率是加力的 3 倍 */
#define MAX_STEP_MS        2U    /* 任务延迟后每次最多按 2 ms 计算步长，避免追赶式跳变。 */
#define LIMIT_NM_PER_RAD   10.0f /* 保留原限位附近的力矩斜率，肩距端点 0.312 rad、肘 0.117 rad 内收紧。 */

/* 头部重心沿小臂延长线，沿用两段实测水平相位和电机符号。
 * 只对新增的 1.8 kg 建模，原夹爪已经包含在空载拟合中。 */
extern volatile float vofa_head_kg, vofa_gravity_scale;
#define HEAD_WEIGHT_N   (vofa_head_kg * 9.81f)
#define UPPER_M         0.140f
#define HEAD_REACH_M    (0.175f + 0.085f)
#define LOAD_J2_MAX_NM  10.2f
#define LOAD_J3_MAX_NM  5.8f
volatile ArmLoadDiag arm_load;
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

static float limit_torque(const ArmGravityJoint *joint, float torque_nm, float max_nm)
{
    /*
     * 把电机力矩正负换算为关节角增减方向，再选择对应一侧的软件限位。
     * 按距该限位的角度线性缩小允许上限。到达或越过限位时，朝限位的补偿为零。
     * 背离该限位的力矩用另一侧判断。过渡区内低于上限的力矩保留原值。
     */
    const float distance_rad = torque_nm * joint->motor_direction > 0.0f
        ? joint->max_angle_rad - joint->angle_rad
        : joint->angle_rad - joint->min_angle_rad;
    const float limit_nm = clamp(distance_rad * LIMIT_NM_PER_RAD, 0.0f, max_nm);
    return clamp(torque_nm, -limit_nm, limit_nm);
}

/* 换向时最多退到零，不能用快速卸力的斜率跨过零点向另一侧加力。 */
static float slew_torque(float previous, float target, float rise_step)
{
    if (previous * target < 0.0f)
        target = 0.0f;
    const float step = fabsf(target) < fabsf(previous) ? rise_step * RELEASE_RATIO : rise_step;
    return previous + clamp(target - previous, -step, step);
}

void ArmGravity_Reset(uint32_t now_ms)
{
    /* 立即清除补偿及斜坡历史。再次开启时由零开始。 */
    arm_load.requested = arm_load.ready = 0U;
    arm_load.ratio = arm_load.j2_ff = arm_load.j3_ff = 0.0f;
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

    /* 负载开关由夹爪任务更新，任务停更、通信异常或禁止前馈时撤销。
     * 一个周期最多推进 2ms，避免调度恢复后跳变。 */
    if (elapsed_ms > MAX_STEP_MS) elapsed_ms = MAX_STEP_MS;
    if (!controller_online || ARM_GRAVITY_ENABLE != 1U || !arm_load.ready ||
        now_ms - arm_load.last_grip_ms > 100U)
        arm_load.requested = 0U;
    const float r = clamp(arm_load.ratio + elapsed_ms *
        (arm_load.requested ? 0.0008f : -0.00125f), 0.0f, 1.0f);
    arm_load.ratio = r;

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
        target_j2 = clamp(target_j2 * vofa_gravity_scale, -J2_MAX_COMP_NM, J2_MAX_COMP_NM);
        target_j3 = clamp(target_j3 * vofa_gravity_scale, -J3_MAX_COMP_NM, J3_MAX_COMP_NM);
        /* J3 的反馈方向与相对角相反，远端项对两个电机的符号相反。 */
        const float distal = HEAD_WEIGHT_N * HEAD_REACH_M * cosf(forearm_rad - phi_j3);
        target_j2 += r * (distal - HEAD_WEIGHT_N * UPPER_M * cosf(j2->angle_rad - phi_j2));
        target_j3 -= r * distal;
    }

    if (elapsed_ms > MAX_STEP_MS)
        elapsed_ms = MAX_STEP_MS;
    last_update_ms = now_ms;

    /*
     * 用上次输出做起点限制变化量，随后按当前角度再次限制朝限位的力矩。
     * 限位保护优先，因此临近限位时减小力矩的速度可超过常规斜率。
     */
    const float next_j2 = slew_torque(output.j2_nm, target_j2, (J2_RISE_NM_PER_MS + 0.006f * r) * elapsed_ms);
    const float next_j3 = slew_torque(output.j3_nm, target_j3, (J3_RISE_NM_PER_MS + 0.004f * r) * elapsed_ms);
    /* 原限位方向衰减仍然生效。总上限随载荷系数恢复空载值。 */
    output.j2_nm = limit_torque(j2, next_j2, J2_MAX_COMP_NM + r * (LOAD_J2_MAX_NM - J2_MAX_COMP_NM));
    output.j3_nm = limit_torque(j3, next_j3, J3_MAX_COMP_NM + r * (LOAD_J3_MAX_NM - J3_MAX_COMP_NM));
    arm_load.j2_ff = output.j2_nm;
    arm_load.j3_ff = output.j3_nm;
    return output;
}
