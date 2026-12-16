/* 只由 arm_task 调用。CAN 中断负责收包，不能在这里以外补使能或重置目标。
 * 从 arm_mode_change_control_transit 看入口，arm_stop 看停机，arm_can_send 看最终输出。 */
#include "arm_safe.h"
#include "main.h"
#include "cmsis_os.h"
#include "can_buffer.h"
#include "dm_motor_drv.h"
#include "jiazhua_State.h"
#include "math.h"
#include "string.h"

volatile arm_diag_t arm_diag;
static uint32_t cycle_ms, rc_ms;
static uint8_t freeze_targets;
static uint8_t rc_valid, hand_valid;
static arm_request_e request;

static DM_Motor_t * const motor[MOTOR_NUM] =
{
    &arm_control.arm_j1_motor, &arm_control.arm_j2_motor,
    &arm_control.arm_j3_motor, &arm_control.arm_j4_motor,
    &arm_control.arm_jiazhua_motor
};

/* 一次循环只使用同一批快照。中断和 CAN 解码任务不写这里的目标。 */
static ArmCanFeedback_t feedback[MOTOR_NUM];
static RC_ctrl_t rc;
static arm_snapshot_t hand;
static fp32 target[MOTOR_NUM];
static fp32 last_hand[JOINT_NUM];

typedef struct
{
    uint32_t enable_ms, hold_ms, stall_ms;
    uint8_t confirmed, stalling;
} arm_axis_t;

typedef struct
{
    arm_state_e state;
    arm_axis_t axis[MOTOR_NUM];
    uint32_t last_ms, poll_ms, ready_ms, confirm_ms, hand_epoch;
    uint8_t timing, confirming, claw_requested;
#if ARM_MASTER_ONLY
    uint32_t request_ms;
    uint16_t master_key;
    uint8_t presses;
#if ARM_KEIL_ACTIVE
    uint8_t keil_stage, edge_mask, edge_started, hand_hold_mask;
    fp32 start_rad[JOINT_NUM], edge_hand_start[JOINT_NUM];
#endif
#endif
} arm_run_t;
static arm_run_t run;

static void arm_set_state(arm_state_e state)
{
    run.state = state;
    arm_diag.state = state;
}

static void arm_stop(arm_reason_e reason, uint8_t joint, uint32_t now);

#if ARM_KEIL_ACTIVE
/* Keil 临时调试：只有 keil_cmd 为写入口，状态镜像不能直接打开输出。
 * 0 停止；就绪后写一次 1，持续校验通过才启动。无排队、无自动续期。
 * C_DEBUGEN 只是必要条件，不能用它判定探针仍连接或代替硬件急停。 */
static void arm_keil_reset(void)
{
    run.hand_hold_mask = 0U;
    run.keil_stage = 0U;
    run.edge_mask = run.edge_started = arm_diag.edge_mask = 0U;
    arm_diag.keil_stage = 0U;
    arm_diag.keil_cmd = 0U;
    arm_diag.left_ms = 0U;
}

static uint8_t arm_keil_ready(uint32_t now)
{
    uint32_t cmd = arm_diag.keil_cmd;
    if (!run.timing)
    {
        run.timing = 1U;
        run.ready_ms = now;
        run.hand_epoch = hand.epoch;
        run.master_key = hand.key;
    }
    if (run.master_key != hand.key)
    {
        arm_stop(ARM_WAIT_SWITCH, 0U, now);
        return 0U;
    }
    if (run.keil_stage == 0U)
    {
        /* 未连续对齐时不接受提前写入的值。 */
        arm_diag.keil_cmd = 0U;
        if (now - run.ready_ms < ARM_READY_TIME_MS) return 0U;
        if (run.state == ARM_LOCKED)
        {
            arm_set_state(ARM_READY);
            arm_diag.reason = ARM_OK;
            arm_diag.joint = arm_diag.motor_status = 0U;
        }
        arm_diag.keil_stage = run.keil_stage = 1U;
        return 0U;
    }
    if (run.keil_stage == 1U)
    {
        if (cmd != 1U)
        {
            if (cmd != 0U) arm_diag.keil_cmd = 0U;
            return 0U;
        }
        if (CAN_ArmOutputFault() && !CAN_ArmClearOutputFault())
        {
            arm_stop(ARM_CAN_ERROR, 0U, now);
            return 0U;
        }
        run.confirm_ms = now;
        arm_diag.keil_stage = run.keil_stage = 2U;
    }
    if (cmd != 1U)
    {
        arm_stop(ARM_WAIT_SWITCH, 0U, now);
        return 0U;
    }
    if (now - run.confirm_ms < ARM_CONFIRM_MS) return 0U;
    arm_diag.keil_stage = run.keil_stage = 3U;
    return 1U;
}
#endif

void arm_safe_init(void)
{
    uint8_t i;
    CAN_ArmSetOutput(CAN_ARM_OFF);   // 先禁止运动、清旧帧、请求失能，不逐个使能
    memset(&run, 0, sizeof(run));
    memset(last_hand, 0, sizeof(last_hand));
    arm_diag.joint_mask = ARM_JOINT_MASK;
    arm_diag.gap[0] = 0.0f;
    arm_diag.master_presses = 0U;
#if ARM_KEIL_ACTIVE
    arm_keil_reset();
#endif
    arm_control.Arm_rc_ctrl = &rc;
    arm_control.arm_ctrl = get_arm_control_point();
    for (i = 0; i < MOTOR_NUM; i++)
    {
        motor[i]->arm_motor_measure = &feedback[i].motor;
        motor[i]->offset_rad = arm_param[i].offset;
        motor[i]->min_relative_angle = arm_param[i].min;
        motor[i]->max_relative_angle = arm_param[i].max;
    }
    jiazhua_reset(0U, 0U);
    Arm_behaviour_mode_set(&arm_control, ARM_ZERO_FORCE);
    arm_set_state(ARM_LOCKED);
    run.last_ms = HAL_GetTick();
    run.poll_ms = run.last_ms - ARM_POLL_MS;
}

static uint8_t arm_motor_status(uint8_t i)
{
    return feedback[i].fault ? feedback[i].fault : feedback[i].motor.err;
}

/* 停机只请求失能，不发回零、软保持或补使能帧。失能可能下落，必须另有机械支撑。 */
static void arm_stop(arm_reason_e reason, uint8_t joint, uint32_t now)
{
    arm_diag.can_fault = CAN_ArmOutputFault();
    CAN_ArmSetOutput(CAN_ARM_OFF);
    Arm_behaviour_mode_set(&arm_control, ARM_ZERO_FORCE);
    arm_control.arm_jiazhua_motor.arm_motor_mode = ARM_MOTOR_RAW;
    jiazhua_reset(hand.key, rc.key.v);
    run.timing = run.confirming = run.claw_requested = 0U;
    arm_diag.master_presses = 0U;
#if ARM_KEIL_ACTIVE
    arm_keil_reset();
#endif
    memset(run.axis, 0, sizeof(run.axis));
    arm_diag.gripper_on = 0U;
    if (run.state != ARM_FAULT)
    {
        arm_diag.reason = reason;
        arm_diag.joint = joint;
        arm_diag.motor_status = joint ? arm_motor_status(joint - 1U) : 0U;
        arm_diag.stop_ms = now;
        arm_set_state(reason == ARM_WAIT_SWITCH ? ARM_LOCKED : ARM_FAULT);
    }
}

void arm_safe_read_feedback(void)
{
    CAN_ArmReadFeedback(feedback);
}

/* 失能时只读位置。若发现电机仍在使能，则重复请求失能，绝不自动恢复。 */
static void arm_poll(uint32_t now)
{
    uint8_t i;
    if (now - run.poll_ms < ARM_POLL_MS) return;
    run.poll_ms = now;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        uint8_t off = (run.state == ARM_LOCKED || run.state == ARM_FAULT ||
                       run.state == ARM_READY || (i == CLAW && !run.claw_requested) ||
                       (i == 0U && !ARM_USE_WAIST));
        if (off && feedback[i].motor.err == 1U)
            DMM_disable_motor_mode(arm_param[i].id, MIT_MODE);
        /* 已使能也可能只有查询应答。反馈连续时不额外占用总线。
         * 每轮最多补查一次，等其他轴使能期间也保持已确认轴的反馈。
         * 查询不刷新接收时间，不补使能，不改变停机条件。 */
        if (off || !run.axis[i].confirmed || run.state == ARM_ENABLING ||
            now - feedback[i].arrival_ms >= ARM_POLL_MS / 2U)
            read_motor_ctrl_fbdata(arm_param[i].id);
    }
}

static uint8_t arm_in_range(uint8_t i, fp32 angle)
{
    return angle >= arm_param[i].min + ARM_MARGIN_RAD && angle <= arm_param[i].max - ARM_MARGIN_RAD;
}

/* 正向判定也能拒绝 NaN。超过软限位拒绝运动，禁止把越界位置强拉回端点。 */
#if ARM_KEIL_ACTIVE
#define ARM_EDGE_TOL_RAD       0.005f  // 吸收端点测量误差，绝不放宽正常跟随的限位
/* 仅在零增益等待时容忍主手抖动，实臂反馈和退出运动仍用原限位。 */
#define ARM_EDGE_WAIT_NOISE_RAD  0.025f
/* 正常跟随时主手允许越过软限位的距离，越界轴冻结，不追向端点。 */
#define ARM_HAND_OVERRUN_RAD     0.070f
#define ARM_EDGE_START_RAD     0.015f  // 授权后手动向内移动至少这么多才采纳
#define ARM_EDGE_LEAD_RAD      0.020f  // 指令领先实臂的最大距离
#define ARM_EDGE_KP            3.0f
#define ARM_EDGE_EXIT_RAD      0.060f

static fp32 arm_edge_inward(uint8_t i, fp32 angle)
{
    return i == ARM_J2 ? -angle : angle;
}

static uint8_t arm_edge_axis(uint8_t i)
{
    return i == ARM_J2 || i == ARM_J3;
}

static uint8_t arm_edge_selected(uint8_t i)
{
    return (run.edge_mask & (1U << i)) != 0U;
}

/* 仅退出阶段使用受限目标。保留原始主手值检查跳变和切换对齐。 */
static fp32 arm_edge_command(uint8_t i)
{
    if (run.state == ARM_TRACK && arm_edge_selected(i) &&
        arm_edge_inward(i, target[i]) > ARM_EDGE_EXIT_RAD && arm_in_range(i, target[i]))
        return arm_edge_inward(i, ARM_EDGE_EXIT_RAD);
    return target[i];
}

static uint8_t arm_edge_motor_ok(uint8_t i, fp32 angle, uint8_t active)
{
    const fp32 inward = arm_edge_inward(i, angle);
    if (!arm_edge_axis(i) || !(inward >= -ARM_EDGE_TOL_RAD)) return 0U;
    if (!active) return inward < 0.05f;
    return arm_edge_selected(i) &&
           inward >= arm_edge_inward(i, run.start_rad[i]) - ARM_EDGE_TOL_RAD;
}

static uint8_t arm_edge_outward(uint8_t i, fp32 angle)
{
    return arm_edge_inward(i, angle) <
           arm_edge_inward(i, run.start_rad[i]) - ARM_EDGE_TOL_RAD;
}
#endif

/* Keil Watch: keep the failing sample while the fault is latched.
 * frames == 0 means no valid sample yet, so age_ms is unavailable. */
volatile struct
{
    uint32_t joint, frames, age_ms, limit_ms, tick_ms;
    arm_state_e state;
} arm_rx_loss;

static arm_reason_e arm_report_rx_loss(uint8_t i, uint32_t now, uint32_t limit)
{
    if (run.state != ARM_FAULT)
    {
        arm_rx_loss.joint = i + 1U;
        arm_rx_loss.frames = feedback[i].count;
        arm_rx_loss.age_ms = feedback[i].count ? now - feedback[i].arrival_ms : 0U;
        arm_rx_loss.limit_ms = limit;
        arm_rx_loss.state = run.state;
        arm_rx_loss.tick_ms = now;
    }
    return ARM_FEEDBACK_LOST;
}

static arm_reason_e arm_check_motor(uint8_t i, uint32_t now, uint8_t active)
{
    const DMMotor_measure_t *m = &feedback[i].motor;
    arm_axis_t *a = &run.axis[i];
    uint32_t max_age = ARM_ENABLE_FEEDBACK_MS;
    if (active && a->confirmed)
        max_age = i == CLAW ? ARM_FREEZE_FEEDBACK_MS : ARM_RUN_FEEDBACK_MS;
#if ARM_KEIL_ACTIVE
    /* Allow late replies only in standby, never during authorization. */
    if (!active && i != CLAW && arm_diag.keil_cmd != 1U && run.keil_stage < 2U)
        max_age = ARM_IDLE_FEEDBACK_MS;
#endif
    if (feedback[i].fault || m->err > 1U) return ARM_MOTOR_ERROR;
    if (!feedback[i].count || now - feedback[i].arrival_ms > max_age)
        return arm_report_rx_loss(i, now, max_age);
    if (!active && m->err != 0U) return ARM_MOTOR_ERROR;
#if ARM_KEIL_ACTIVE
    if (active && arm_edge_selected(i) && arm_edge_outward(i, motor[i]->relative_angle))
        return ARM_ANGLE_LIMIT;
    if (!arm_in_range(i, motor[i]->relative_angle) &&
        !arm_edge_motor_ok(i, motor[i]->relative_angle, active)) return ARM_ANGLE_LIMIT;
#else
    if (!arm_in_range(i, motor[i]->relative_angle)) return ARM_ANGLE_LIMIT;
#endif
    if (!(m->T_Mos < ARM_TEMP_LIMIT_C && m->T_Rotor < ARM_TEMP_LIMIT_C)) return ARM_OVERHEAT;
    if (!(fabsf(m->vel) <= ARM_MAX_RAD_S)) return ARM_OVERSPEED;
    if (!(fabsf(m->tor) < ARM_TORQUE_LIMIT_NM)) return ARM_OVERTORQUE;
    if (!active || !a->confirmed)
    {
        if (fabsf(m->vel) > ARM_STILL_RAD_S) return ARM_OVERSPEED;
        if (!active) return ARM_OK;

        /* 只接受使能之后新到的反馈。必须在有限时间内等到 err==1。 */
        if (now - a->enable_ms >= ARM_ENABLE_TIMEOUT_MS) return ARM_ENABLE_TIMEOUT;
        if (m->err == 0U || now - feedback[i].arrival_ms >= now - a->enable_ms)
            return ARM_OK;
        if (now - feedback[i].arrival_ms > ARM_RUN_FEEDBACK_MS)
            return arm_report_rx_loss(i, now, ARM_RUN_FEEDBACK_MS);
        a->confirmed = 1U;
        a->hold_ms = now;
        if (i == CLAW) motor[i]->relative_angle_set = motor[i]->relative_angle;
    }

    if (m->err != 1U) return ARM_MOTOR_ERROR;
    if (run.state == ARM_ENABLING)
        return fabsf(m->vel) <= ARM_STILL_RAD_S ? ARM_OK : ARM_OVERSPEED;
    if (!(fabsf(motor[i]->relative_angle_set - motor[i]->relative_angle) <= ARM_TRACK_ERROR_RAD))
        return ARM_TRACK_ERROR;

    /* 位置跟不上或持续静止出力时锁止，不允许小误差一直顶住。 */
    if (fabsf(m->vel) < ARM_STILL_RAD_S &&
        (fabsf(m->tor) >= ARM_STALL_TORQUE_NM ||
         fabsf(motor[i]->relative_angle_set - motor[i]->relative_angle) >
#if ARM_KEIL_ACTIVE
             (arm_edge_selected(i) ? 0.012f : 0.03f)
#else
             0.03f
#endif
        ))
    {
        if (!a->stalling) a->stall_ms = now;
        a->stalling = 1U;
        if (now - a->stall_ms >= ARM_STALL_MS) return ARM_STALL;
    }
    else
        a->stalling = 0U;
    return ARM_OK;
}

static arm_reason_e arm_check_hand(uint8_t i)
{
#if ARM_KEIL_ACTIVE
    const uint8_t edge = arm_edge_selected(i) ||
        ((run.state == ARM_LOCKED || run.state == ARM_READY || run.state == ARM_FAULT) &&
         !arm_in_range(i, motor[i]->relative_angle) &&
         arm_edge_motor_ok(i, motor[i]->relative_angle, 0U));
    if (edge)
    {
        const fp32 inward = arm_edge_inward(i, arm_edge_command(i));
        const uint8_t waiting = arm_edge_selected(i) &&
            run.state == ARM_TRACK && !(run.edge_started & (1U << i));
        /* Never apply this allowance to motor feedback or a moving axis. */
        const fp32 hand_tol = waiting ? ARM_EDGE_WAIT_NOISE_RAD : ARM_EDGE_TOL_RAD;
        if (!(inward >= -hand_tol && inward <= ARM_EDGE_RANGE_RAD))
            return ARM_ANGLE_LIMIT;
        if (run.state == ARM_TRACK &&
            inward + hand_tol < arm_edge_inward(i, motor[i]->relative_angle_set))
            return ARM_ANGLE_LIMIT;
    }
    else if (!arm_in_range(i, target[i]))
    {
        /* 只处理跟随中的主手小幅越界。保留原始目标供跳变、超前和 gap 检查。 */
        if (run.state != ARM_TRACK || run.edge_mask ||
            !(target[i] >= arm_param[i].min + ARM_MARGIN_RAD - ARM_HAND_OVERRUN_RAD &&
              target[i] <= arm_param[i].max - ARM_MARGIN_RAD + ARM_HAND_OVERRUN_RAD))
            return ARM_ANGLE_LIMIT;
    }
#else
    if (!arm_in_range(i, target[i])) return ARM_ANGLE_LIMIT;
#endif
    if (fabsf(target[i] - last_hand[i]) > ARM_HAND_JUMP_RAD) return ARM_HAND_JUMP;
    if (run.state != ARM_TRACK
#if ARM_KEIL_ACTIVE
        || (run.edge_mask && !edge)
#endif
       )
    {
        if (fabsf(arm_diag.gap[i]) > ARM_ALIGN_RAD) return ARM_NOT_ALIGNED;
    }
#if ARM_KEIL_ACTIVE
    else if (!run.edge_mask)
    {
        /* 正常跟随时主手连续走快，只暂停该轴。单帧突跳仍由上面拦截。
         * 主手回到当前指令附近再继续，避免停手后实臂追赶远处目标。 */
        const uint8_t bit = (uint8_t)(1U << i);
        const fp32 lead = fabsf(target[i] - motor[i]->relative_angle_set);
        if (lead > ARM_HAND_LEAD_RAD)
            run.hand_hold_mask |= bit;
        else if (lead <= ARM_ALIGN_RAD && arm_in_range(i, target[i]))
            run.hand_hold_mask &= (uint8_t)~bit;
    }
#endif
#if ARM_KEIL_ACTIVE
    else if (fabsf(arm_edge_command(i) - motor[i]->relative_angle_set) > ARM_HAND_LEAD_RAD)
#else
    else if (fabsf(target[i] - motor[i]->relative_angle_set) > ARM_HAND_LEAD_RAD)
#endif
        return ARM_HAND_JUMP;
    return ARM_OK;
}

/* 主手只发送 PB12 的自锁状态，无法识别按住多久。首帧、重连、姿态
 * 不合格期间的翻转均不算按键。运行中一次翻转立即请求停机。 */
#if ARM_MASTER_ONLY && !ARM_KEIL_ACTIVE
static uint8_t arm_master_ready(uint32_t now)
{
    if (!run.timing)
    {
        run.timing = 1U;
        run.ready_ms = now;
        run.hand_epoch = hand.epoch;
        run.master_key = hand.key;
        run.presses = 0U;
    }
    if (now - run.ready_ms < ARM_READY_TIME_MS)
    {
        if (run.master_key != hand.key) run.ready_ms = now;
        run.master_key = hand.key;
        return 0U;
    }
    /* 保留首次故障和出错轴，直到操作者重新完成授权。 */
    if (run.state == ARM_LOCKED)
    {
        arm_set_state(ARM_READY);
        arm_diag.reason = ARM_OK;
        arm_diag.joint = arm_diag.motor_status = 0U;
    }

    if (run.presses && run.presses < 3U && now - run.request_ms > ARM_READY_WINDOW_MS)
    {
        arm_stop(ARM_WAIT_SWITCH, 0U, now);
        return 0U;
    }
    if (run.master_key != hand.key)
    {
        if (run.presses >= 3U ||
            (run.presses && now - run.confirm_ms < ARM_MASTER_KEY_GAP_MS))
        {
            arm_stop(ARM_WAIT_SWITCH, 0U, now);  // 过快或第四次翻转，取消整组
            return 0U;
        }
        run.master_key = hand.key;
        if (run.presses == 0U) run.request_ms = now;
        run.confirm_ms = now;
        run.presses++;
        arm_diag.master_presses = run.presses;
    }
    if (run.presses != 3U || now - run.confirm_ms < ARM_CONFIRM_MS) return 0U;
    if (CAN_ArmOutputFault() && !CAN_ArmClearOutputFault())
    {
        arm_stop(ARM_CAN_ERROR, 0U, now);
        return 0U;
    }
    return 1U;
}
#elif !ARM_MASTER_ONLY
/* 原拨杆授权流程。下档准备、上档确认，允许短暂经过中档。 */
static uint8_t arm_remote_ready(arm_request_e request, uint32_t now)
{
    if (request == ARM_REQUEST_RESET)
    {
        run.confirming = 0U;
        if (!run.timing)
        {
            run.timing = 1U;
            run.ready_ms = now;
            run.hand_epoch = hand.epoch;
        }
        if (run.state == ARM_READY)
        {
            run.ready_ms = now;   // 离开下档后才开始计算授权窗口
            return 0U;
        }
        if (now - run.ready_ms < ARM_READY_TIME_MS) return 0U;
        if (CAN_ArmOutputFault() && !CAN_ArmClearOutputFault())
        {
            arm_stop(ARM_CAN_ERROR, 0U, now);
            return 0U;
        }
        arm_set_state(ARM_READY);
        arm_diag.reason = ARM_OK;
        arm_diag.joint = arm_diag.motor_status = arm_diag.can_fault = 0U;
        run.ready_ms = now;
        return 0U;
    }

    if (CAN_ArmOutputFault())
    {
        arm_stop(ARM_CAN_ERROR, 0U, now);
        return 0U;
    }
    if (now - run.ready_ms > ARM_READY_WINDOW_MS)
    {
        arm_stop(ARM_WAIT_SWITCH, 0U, now);
        return 0U;
    }
    if (request == ARM_REQUEST_MIDDLE)
    {
        run.confirming = 0U;
        return 0U;
    }
    if (!run.confirming)
    {
        run.confirming = 1U;
        run.confirm_ms = now;
    }
    if (now - run.confirm_ms < ARM_CONFIRM_MS) return 0U;
    return 1U;
}
#endif

/* 所有授权入口共用同一套对齐、反馈、故障和单次使能检查。 */
static void arm_prepare(arm_request_e request, arm_reason_e reason, uint8_t joint, uint32_t now)
{
    uint8_t i;
#if !ARM_MASTER_ONLY
    if (reason == ARM_OK && !Arm_sticks_centered(&rc)) reason = ARM_WAIT_SWITCH;
    if (reason == ARM_OK && request != ARM_REQUEST_RESET && run.state != ARM_READY)
        reason = ARM_WAIT_SWITCH;
#endif
    if (reason == ARM_OK && request == ARM_REQUEST_STOP) reason = ARM_WAIT_SWITCH;
    if (reason != ARM_OK)
    {
        run.timing = run.confirming = 0U;
        arm_diag.master_presses = 0U;
#if ARM_KEIL_ACTIVE
        arm_keil_reset();
#endif
        if (run.state != ARM_FAULT)
        {
            arm_set_state(ARM_LOCKED);
            arm_diag.reason = reason;
            arm_diag.joint = joint;
            arm_diag.motor_status = joint ? arm_motor_status(joint - 1U) : 0U;
        }
        return;
    }
#if ARM_KEIL_ACTIVE
    if (!arm_keil_ready(now)) return;
    if (arm_diag.keil_cmd != 1U)
    {
        arm_stop(ARM_WAIT_SWITCH, 0U, now);
        return;
    }
    run.edge_mask = run.edge_started = 0U;
    for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
    {
        run.start_rad[i] = motor[i]->relative_angle;
        run.edge_hand_start[i] = target[i];
        if (!arm_in_range(i, motor[i]->relative_angle))
            run.edge_mask |= (uint8_t)(1U << i);
    }
    arm_diag.edge_mask = run.edge_mask;
#elif ARM_MASTER_ONLY
    if (!arm_master_ready(now)) return;
#else
    if (!arm_remote_ready(request, now)) return;
#endif
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    if (CAN_ArmOutputFault())
    {
        arm_stop(ARM_CAN_ERROR, 0U, now);
        return;
    }
    arm_diag.reason = ARM_OK;
    arm_diag.joint = arm_diag.motor_status = arm_diag.can_fault = 0U;
    arm_set_state(ARM_ENABLING);
    for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
    {
        run.axis[i].enable_ms = now;
        DMM_enable_motor_mode(arm_param[i].id, MIT_MODE);
    }
}

/* 目标只有一个更新路径。首帧已经由确认反馈锁存，保持阶段不追主手。
 * 以“上次指令”作步进起点，反馈滞后只触发停机，绝不用反馈重置斜坡。 */
static arm_reason_e arm_limit_target(uint8_t i, uint32_t now)
{
    DM_Motor_t *m = motor[i];
    fp32 step = 0.0f;
    /* Hold the last setpoint across a brief gap, never chase stale feedback. */
    if (freeze_targets) return ARM_OK;
#if ARM_KEIL_ACTIVE
    if (run.edge_mask)
    {
        /* 本次授权只退出端点。其他轴不追手，且 CAN 层不给它们刚度。 */
        if (!arm_edge_selected(i)) return ARM_OK;
        if (run.state == ARM_TRACK)
        {
            const uint8_t bit = (uint8_t)(1U << i);
            const fp32 inward_hand = arm_edge_inward(i, arm_edge_command(i));
            const fp32 inward_actual = arm_edge_inward(i, m->relative_angle);
            const fp32 inward_set = arm_edge_inward(i, m->relative_angle_set);
            if (arm_edge_inward(i, target[i]) >= arm_edge_inward(i, run.edge_hand_start[i]) + ARM_EDGE_START_RAD)
                run.edge_started |= bit;
            if (run.edge_started & bit)
            {
                fp32 desired = inward_hand;
                if (desired > inward_actual + ARM_EDGE_LEAD_RAD)
                    desired = inward_actual + ARM_EDGE_LEAD_RAD;
                if (desired > ARM_EDGE_EXIT_RAD) desired = ARM_EDGE_EXIT_RAD;
                if (desired > inward_set)
                {
                    step = desired - inward_set;
                    if (step > ARM_TARGET_STEP) step = ARM_TARGET_STEP;
                    m->relative_angle_set = arm_edge_inward(i, inward_set + step);
                }
            }
        }
        return ARM_OK;
    }
#endif
    if (run.state == ARM_TRACK && now - run.axis[i].hold_ms >= ARM_GAIN_RAMP_MS)
    {
#if ARM_KEIL_ACTIVE
        /* 回到行程后从上一指令继续限速跟随，不积累越界期间的位移。 */
        if (!(run.hand_hold_mask & (1U << i)) && arm_in_range(i, target[i]))
#endif
            step = target[i] - m->relative_angle_set;
        if (step > ARM_TARGET_STEP) step = ARM_TARGET_STEP;
        if (step < -ARM_TARGET_STEP) step = -ARM_TARGET_STEP;
    }
    m->relative_angle_set += step;
    if (!arm_in_range(i, m->relative_angle_set)) return ARM_ANGLE_LIMIT;
    if (!(fabsf(m->relative_angle_set - m->relative_angle) <= ARM_TRACK_ERROR_RAD))
        return ARM_TRACK_ERROR;

    return ARM_OK;
}

uint8_t DM_joint_relative_angle_limit(uint8_t i)
{
    arm_reason_e reason = arm_limit_target(i, cycle_ms);
    if (reason == ARM_OK) return 1U;
    arm_stop(reason, i + 1U, cycle_ms);
    return 0U;
}

#if !ARM_MASTER_ONLY
/* 夹爪单独等待新按键和本轴反馈。夹爪离线时不影响关节准备；
 * 一旦授权夹爪，它与各关节使用同一套停机条件。 */
static arm_reason_e arm_gripper_control(uint32_t now)
{
    arm_reason_e reason;
    if (run.state != ARM_TRACK)
    {
        jiazhua_reset(hand.key, rc.key.v);
        return ARM_OK;
    }
    if (jiazhua_choose(hand.key, rc.key.v, &target[CLAW]) && !run.claw_requested)
    {
        reason = arm_check_motor(CLAW, now, 0U);
        if (reason != ARM_OK) return reason;
        if (!arm_in_range(CLAW, target[CLAW])) return ARM_GRIPPER_ERROR;
        run.claw_requested = 1U;
        run.axis[CLAW].enable_ms = now;
        CAN_ArmSetOutput(CAN_ARM_WITH_GRIPPER);
        if (CAN_ArmOutputFault()) return ARM_CAN_ERROR;
        DMM_enable_motor_mode(arm_param[CLAW].id, MIT_MODE);
    }
    if (!run.claw_requested) return ARM_OK;
    reason = arm_check_motor(CLAW, now, 1U);
    if (run.axis[CLAW].confirmed)
    {
        arm_diag.gripper_on = 1U;
        motor[CLAW]->arm_motor_mode = ARM_MOTOR_CONTROL;
    }
    return reason;
}

uint8_t arm_gripper_active(void)
{
    return run.axis[CLAW].confirmed;
}
#endif

static uint8_t arm_active(void)
{
    return run.state == ARM_ENABLING || run.state == ARM_HOLD || run.state == ARM_TRACK;
}

/* 这里只读取请求。主手角度只转换一次，检查和跟随共用同一份 target。 */
void arm_set_mode(void)
{
    rc_valid = rc_get_snapshot(&rc, &rc_ms);
    hand_valid = arm_get_snapshot(&hand);
#if ARM_MASTER_ONLY
    
/* 无遥控器也能工作。若检测到在线遥控器，仍接受停机信号，不授予启动权。 */
    request = ARM_REQUEST_CUSTOM;
    if ((arm_active() && hand.key != run.master_key) ||
        (rc_valid && ((rc.key.v & KEY_PRESSED_OFFSET_B) || rc.custom_l ||
                      rc.pause_btn || rc.rc.s[1] == RC_SW_DOWN)))
        request = ARM_REQUEST_STOP;
#else
    request = Arm_behaviour_set(&rc);
#endif
    get_arm_control_data(&hand, target);
    arm_diag.hand_streak = hand.streak;
}

/* 锁住当前实测位置，先让位置环从零刚度开始建立。 */
static void arm_enter_hold(uint32_t now)
{
    uint8_t i;
    for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
    {
        run.axis[i].hold_ms = now;
        run.axis[i].stalling = 0U;
        motor[i]->relative_angle_set = motor[i]->relative_angle;
    }
    Arm_behaviour_mode_set(&arm_control, ARM_CUSTOM_ANGLE);
    arm_set_state(ARM_HOLD);
}


/* 未授权或等待电机应答时返回 0，调用方不能计算或发送位置指令。 */
uint8_t arm_mode_change_control_transit(void)
{
    uint8_t i, joint = 0U;
    uint8_t active = arm_active();
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - run.last_ms;
    arm_reason_e reason = ARM_OK;
    cycle_ms = now;
    freeze_targets = 0U;
    run.last_ms = now;
#if !ARM_MASTER_ONLY
    if (!rc_valid || now - rc_ms > RC_TIMEOUT_MS) reason = ARM_RC_LOST;
    else
#endif
    if (dt > ARM_LOOP_TIMEOUT_MS) reason = ARM_LOOP_TIMEOUT;
    else if (!hand_valid || now - hand.rx_ms > ARM_CTRL_TIMEOUT_MS ||
             hand.streak < ARM_HAND_FRAMES ||
             ((active || run.timing) && hand.epoch != run.hand_epoch))
        reason = ARM_HAND_LOST;
    else if (active && request != ARM_REQUEST_CUSTOM) reason = ARM_WAIT_SWITCH;
#if ARM_KEIL_ACTIVE
    else if (!(CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk))
        reason = ARM_KEIL_REQUIRED;
    /* 端点退出没有固定时限，停止命令与故障仍优先。 */
    else if (active && arm_diag.keil_cmd != 1U)
        reason = ARM_WAIT_SWITCH;
#endif

    for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
    {
        if (active && now - feedback[i].arrival_ms > ARM_FREEZE_FEEDBACK_MS)
            freeze_targets = 1U;
        arm_diag.gap[i] = target[i] - motor[i]->relative_angle;
        if (reason == ARM_OK)
        {
            reason = arm_check_motor(i, now, active);
            if (reason == ARM_OK) reason = arm_check_hand(i);
#if ARM_KEIL_ACTIVE
            /* 参考一次授权时的实测位置，不把主手当前位置重新记为零点。 */
            if (active && run.edge_mask && reason == ARM_OK &&
                (fabsf(arm_edge_command(i) - run.start_rad[i]) > ARM_EDGE_RANGE_RAD ||
                 fabsf(motor[i]->relative_angle - run.start_rad[i]) > ARM_EDGE_RANGE_RAD))
                reason = ARM_KEIL_RANGE;
#endif
            if (reason != ARM_OK) joint = i + 1U;
        }
        last_hand[i] = target[i];
    }

    /* 先保留出错轴和状态码。CAN 发送层可能已在中断里先行停机。 */
    if (active && reason == ARM_OK && CAN_ArmOutputFault()) reason = ARM_CAN_ERROR;
    if (!active)
    {
        arm_prepare(request, reason, joint, now);
        return 0U;
    }
    if (reason != ARM_OK)
    {
        arm_stop(reason, joint, now);
        return 0U;
    }
    if (dt < ARM_CONTROL_TIME_MS) return 0U;

#if ARM_KEIL_ACTIVE
    if (!freeze_targets && run.state == ARM_TRACK && run.edge_mask)
    {
        /* 三轴均回到常规范围且重新对齐后，在同一次授权内进入保持。 */
        for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
        {
            const fp32 q = motor[i]->relative_angle;
            if (!arm_in_range(i, q) || !arm_in_range(i, target[i]) ||
                fabsf(arm_diag.gap[i]) > ARM_ALIGN_RAD ||
                (arm_edge_selected(i) && arm_edge_inward(i, q) < 0.055f))
                break;
        }
        if (i == JOINT_NUM)
        {
            run.edge_mask = run.edge_started = arm_diag.edge_mask = 0U;
            arm_enter_hold(now);
        }
    }
#endif

    if (run.state == ARM_ENABLING)
    {
        for (i = ARM_FIRST_AXIS_INDEX; i < JOINT_NUM; i++)
            if (!run.axis[i].confirmed || freeze_targets) return 0U;

        arm_enter_hold(now);
    }
#if !ARM_MASTER_ONLY
    reason = arm_gripper_control(now);
    if (reason != ARM_OK)
    {
        arm_stop(reason, CLAW + 1U, now);
        return 0U;
    }
#endif
    return 1U;
}

/* 每一轴都检查完再发第一帧。发出的是绝对位置，速度和前馈力矩均给 0。
 * 第一帧刚度、阻尼为 0，先保持实测位置，增益建立完再进入跟随。 */
void arm_can_send(void)
{
    uint8_t i, count = JOINT_NUM;
    uint32_t now = cycle_ms;
    if (run.state != ARM_HOLD && run.state != ARM_TRACK) return;
#if !ARM_MASTER_ONLY
    if (arm_gripper_active()) count = MOTOR_NUM;
#endif
    for (i = ARM_FIRST_AXIS_INDEX; i < count; i++)
    {
        if (!(fabsf(motor[i]->given_current) < 12.5f))
        {
            arm_stop(ARM_ANGLE_LIMIT, i + 1U, now);
            return;
        }
    }
    for (i = ARM_FIRST_AXIS_INDEX; i < count; i++)
    {
        uint32_t elapsed = now - run.axis[i].hold_ms;
        fp32 gain = elapsed >= ARM_GAIN_RAMP_MS ? 1.0f : (fp32)elapsed / ARM_GAIN_RAMP_MS;
        fp32 kp = arm_param[i].kp * gain;
        fp32 kd = arm_param[i].kd * gain;
#if ARM_KEIL_ACTIVE
        if (run.edge_mask)
        {
            /* 实臂超前时取消出力，避免位置环把电机拉回机械端点。 */
            kp = 0.0f;
            kd = 0.0f;
            if (run.state == ARM_TRACK && (run.edge_started & (1U << i)) &&
                arm_edge_inward(i, motor[i]->relative_angle_set) >
                arm_edge_inward(i, motor[i]->relative_angle))
                kp = ARM_EDGE_KP;
        }
#endif
        DMM_mit_ctrl(arm_param[i].id, motor[i]->given_current, 0.0f, kp, kd, 0.0f);
        if (CAN_ArmOutputFault())
        {
            arm_stop(ARM_CAN_ERROR, i + 1U, now);
            return;
        }
    }
    if (run.state == ARM_HOLD && now - run.axis[ARM_FIRST_AXIS_INDEX].hold_ms >= ARM_GAIN_RAMP_MS)
        arm_set_state(ARM_TRACK);
}

void arm_safe_poll(void)
{
    arm_poll(cycle_ms);
}
