#include "jiazhua_State.h"
#include "remote_control.h"
#include "arm_set_behaviour.h"
#include "arm_control.h"
#include "CAN_receive.h"
#include "arm_gravity_comp.h"
#include <math.h>

extern arm_control_t arm_control;

uint8_t gripper_state = JIAZHUA_INIT;
/* 夹爪 ID 0x05 的实测绝对位置 pos，单位 rad。目标和限幅共用同一组端点。 */
#define GRIPPER_MIN_ANGLE   (-1.9f)  /* 闭合原-1.95220089f */
#define GRIPPER_MAX_ANGLE   (-0.858129501f)  /* 张开 */

volatile fp32 open_angle  = GRIPPER_MAX_ANGLE;
volatile fp32 close_angle = GRIPPER_MIN_ANGLE;
volatile fp32 init_angle  = GRIPPER_MIN_ANGLE;  /* 保留原来的闭合初始位 */

static void jiazhua_choose(volatile fp32 *add_angle);

/* 闭合时按实测位置渐增加力，触发后固定位置。力矩单位 N·m，位置单位 rad。 */
#define GRIP_FINISH_KP        50.0f  /* 加大夹持推力：误差 0.071rad 时约 3.55N·m */
#define GRIP_HOLD_TOR_NM      1.2f   /* 反馈绝对值触发阈值，非电机硬件限矩 */
#define GRIP_CLOSE_FF_NM      0.50f  /* 恒定前馈，误差接近 0 时仍有基础推力 */
#define GRIP_TOL_RAD          0.01f
#define GRIP_STEP             0.08f   /* 每个新反馈最多增加 8% 助力 */
#define GRIP_CMD_STEP_RAD     0.025f  /* 10 ms 一步，避免全开起步时直接给全行程误差 */
#define GRIP_PROGRESS_RAD     0.01f
#define GRIP_PROGRESS_MS      300U

typedef enum
{
    GRIP_CLOSING = 0,
    GRIP_HOLD_TORQUE,    /* 1 力矩到阈值，保持触发位置 */
    GRIP_HOLD_TARGET,    /* 2 已到闭合点 */
    GRIP_HOLD_STALL,     /* 3 位置无进展，停止加力 */
    GRIP_HOLD_LINK       /* 4 主手离线或反馈中断后恢复 */
} grip_reason_t;

/* Watch 保留上一次闭合记录，下一次闭合才清空。 */
volatile struct
{
    fp32 nearest_pos, last_pos, gap_rad, assist, peak_kp, min_tor;
    uint8_t no_progress;
    grip_reason_t reason;
    fp32 hold_pos;       /* 保持目标，已限制在实测行程内 */
    fp32 trigger_tor;    /* 触发瞬间的有符号反馈力矩 */
    fp32 cmd_pos;
} grip_diag;

/* 1=不到 close_angle 就持续逼近；0=回到旧的力矩/停滞判定。Watch 可直接改。 */
volatile uint8_t grip_pursue_target = 1U;

static uint8_t closing;
static uint8_t interrupted;
static uint8_t ctrl_key_init;
static uint32_t ctrl_epoch;

static fp32 gripper_limit(fp32 pos)
{
    if (pos < GRIPPER_MIN_ANGLE) return GRIPPER_MIN_ANGLE;
    if (pos > GRIPPER_MAX_ANGLE) return GRIPPER_MAX_ANGLE;
    return pos;
}

/* 每 10ms 跟踪 PB13 电平。首帧、重连、切档和故障恢复都必须先见松开。
 * 人工确认只表示头部已夹好。低速且有闭合阻力仅用于排除空夹。 */
static uint8_t load_key_armed, contact_samples, lost_samples;
static uint32_t load_epoch, contact_count;
static void load_cancel(void)
{
    arm_load.requested = arm_load.contact = 0U;
    contact_samples = lost_samples = load_key_armed = 0U;
}

static void load_sample(uint32_t now, uint32_t count, fp32 gap, fp32 speed, fp32 tor)
{
    const uint32_t sample = hand_load_sample;
    const uint8_t level = (uint8_t)sample;
    const uint32_t epoch = sample >> 8;
    if (load_epoch != epoch)
    {
        load_epoch = epoch;
        load_cancel();
    }
    if (arm_behaviour != ARM_CUSTOM_ANGLE || !arm_ctrl_is_online() ||
        (level != 0xB0U && level != 0xB1U) ||
        !isfinite(gap) || !isfinite(speed) || !isfinite(tor))
    {
        load_cancel();
        return;
    }
    arm_load.last_grip_ms = now;
    if (count != contact_count)
    {
        contact_count = count;
        if (gap >= 0.03f && speed < 0.15f && tor <= -0.35f)
        {
            if (contact_samples < 10U) ++contact_samples;
        }
        else contact_samples = 0U;
        arm_load.contact = contact_samples >= 10U;
        /* 夹到空合端或持续失去闭合阻力，禁止自动再次加载。 */
        if (gap < 0.02f || fabsf(tor) < 0.15f)
        {
            if (lost_samples < 10U) ++lost_samples;
            if (lost_samples >= 10U) arm_load.requested = 0U;
        }
        else lost_samples = 0U;
    }
    if (level == 0xB0U) load_key_armed = 1U;
    else if (load_key_armed)
    {
        load_key_armed = 0U;
        if (arm_load.requested) arm_load.requested = 0U;
        else if (arm_load.contact && arm_load.ready && arm_load.ratio == 0.0f)
            arm_load.requested = 1U;
        else ++arm_load.rejected;
    }
}

static void gripper_send(fp32 target, uint32_t now)
{
    static uint32_t last_count, progress_ms;
    static fp32 progress_pos, effort, cmd;
    static grip_reason_t reason;
    fp32 kp = JIAZHUA_DM4310_KP;
    fp32 ff = 0.0f;

    if (gripper_state != JIAZHUA_CLOSE)
    {
        load_cancel();
        closing = interrupted = 0U;
        grip_diag.assist = 0.0f;
        DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, target, 0, kp, JIAZHUA_DM4310_KD, 0);
        return;
    }

    /* 取同一帧的位置、速度和力矩。未收到新反馈不能叠加力。 */
    taskENTER_CRITICAL();
    const uint32_t count = arm_can_diag.grip.feedback_count;
    const DMMotor_measure_t *motor = get_DM_jiazhuan_motor_measure_point();
    const fp32 pos = motor->pos;
    const fp32 speed = motor->vel < 0.0f ? -motor->vel : motor->vel;
    const fp32 tor = motor->tor;
    taskEXIT_CRITICAL();
    const fp32 gap = pos - target;
    load_sample(now, count, gap, speed, tor);

    if (!closing)
    {
        closing = 1U;
        reason = GRIP_CLOSING;
        last_count = count;
        cmd = gripper_limit(pos);
        progress_pos = pos;
        progress_ms = now;
        effort = 0.0f;
        grip_diag.nearest_pos = pos;
        grip_diag.peak_kp = kp;
        grip_diag.min_tor = grip_diag.trigger_tor = grip_diag.hold_pos = 0.0f;
    }

    if (reason == GRIP_CLOSING)
    {
        if (grip_pursue_target)
        {
            /* 位置闭环：不到 close_angle 就一直朝它推进，实际到位才保持。
               力矩阈值/300ms 停滞/主手离线不再中途锁死命令；
               反馈中断与无力档仍由 joint_task 的 fresh/status 分支兜底。 */
            if (gap <= GRIP_TOL_RAD)
                reason = GRIP_HOLD_TARGET;
            else
            {
                cmd -= GRIP_CMD_STEP_RAD;
                if (cmd < target) cmd = target;
                if (cmd < pos - 0.30f) cmd = pos - 0.30f;
                if (cmd > pos) cmd = pos;
                cmd = gripper_limit(cmd);

                /* 加力仍以新反馈为准，避免无反馈时叠加力矩。 */
                if (count != last_count)
                {
                    last_count = count;
                    if (speed < 0.50f)
                    {
                        /* 末段不再按 near 二次泄力：未到位就保持满助力，
                           只按速度 slow 软启动，避免高速时叠加力矩。 */
                        const fp32 slow = speed <= 0.10f ? 1.0f : (0.50f - speed) / 0.40f;
                        effort += GRIP_STEP;
                        if (effort > slow) effort = slow;
                    }
                    else
                        effort = 0.0f;
                }
            }
        }
        else
        {
            /* 原逻辑（力矩/停滞/离线判定），Watch 把 grip_pursue_target 改 0 可回退对照。 */
            /* 力矩优先，正负两个方向都检查。锁存后不因读数回落重新夹紧。 */
            if (interrupted || (arm_behaviour == ARM_CUSTOM_ANGLE && !arm_ctrl_is_online()))
                reason = GRIP_HOLD_LINK;
            else if (tor <= -GRIP_HOLD_TOR_NM || tor >= GRIP_HOLD_TOR_NM)
                reason = GRIP_HOLD_TORQUE;
            else if (gap <= GRIP_TOL_RAD)
                reason = GRIP_HOLD_TARGET;
            else if (count != last_count)
            {
                last_count = count;
                if (progress_pos - pos >= GRIP_PROGRESS_RAD)
                {
                    progress_ms = now;
                    progress_pos = pos;
                }
                else if (now - progress_ms >= GRIP_PROGRESS_MS)
                    reason = GRIP_HOLD_STALL;

                /* 不再按固定秒数退出，靠位置进展、力矩和反馈决定何时结束。 */
                cmd -= GRIP_CMD_STEP_RAD;
                if (cmd < target) cmd = target;
                if (cmd < pos - 0.30f) cmd = pos - 0.30f;
                if (cmd > pos) cmd = pos;
                cmd = gripper_limit(cmd);
                if (speed < 0.50f)
                {
                    const fp32 error = gap - GRIP_TOL_RAD;
                    const fp32 slow = speed <= 0.10f ? 1.0f : (0.50f - speed) / 0.40f;
                    const fp32 near = error >= 0.04f ? 1.0f : error / 0.04f;
                    effort += GRIP_STEP * (error >= 0.10f ? 1.0f : error / 0.10f);
                    if (effort > slow * near) effort = slow * near;
                }
                else
                    effort = 0.0f;
            }
        }

        if (reason != GRIP_CLOSING)
        {
            /* 只记录一次，不能每周期把保持点更新为实际位置。 */
            /* 到位后 kp 维持 GRIP_FINISH_KP 抗回弹；其余保持原因仍归零。 */
            effort = (grip_pursue_target && reason == GRIP_HOLD_TARGET) ? 1.0f : 0.0f;
            cmd = reason == GRIP_HOLD_TARGET ? target : gripper_limit(pos);
            grip_diag.hold_pos = cmd;
            grip_diag.trigger_tor = tor;
        }
    }
    kp += (GRIP_FINISH_KP - kp) * effort;
    if (grip_pursue_target && reason == GRIP_CLOSING)
        ff = -GRIP_CLOSE_FF_NM;          /* 未到位恒定推力，跨过最后 0.01 rad */
    else
        ff = -GRIP_CLOSE_FF_NM * effort;
    /* 原算法末段 KP 已达 50。附加夹持只加前馈和阻尼，
       按位置项预算限制新增闭合力矩，避免大误差时继续叠加。 */
    const fp32 load = arm_load.ratio;
    fp32 extra = vofa_grip_nm * load;
    const fp32 margin = 6.0f - (kp * fabsf(cmd - pos) + fabsf(ff));
    if (extra > margin) extra = margin;
    if (extra > 0.0f && tor > -6.0f) ff -= extra;
    grip_diag.reason = reason;
    grip_diag.no_progress = (reason == GRIP_HOLD_STALL);
    grip_diag.assist = effort;
    grip_diag.gap_rad = gap;
    grip_diag.last_pos = pos;
    grip_diag.cmd_pos = cmd;
    if (pos < grip_diag.nearest_pos) grip_diag.nearest_pos = pos;
    if (kp > grip_diag.peak_kp) grip_diag.peak_kp = kp;
    if (tor < grip_diag.min_tor) grip_diag.min_tor = tor;
    DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, cmd, 0, kp, JIAZHUA_DM4310_KD + 0.10f * load, ff);
}

void joint_task(void const *pvParameters)
{
    volatile fp32 control_angle = 0.0f;
    uint32_t last_cmd = 0U;
    vTaskDelay(500);

    while (1)
    {
        const uint32_t now = HAL_GetTick();
        const uint8_t fresh = arm_can_diag.grip.feedback_count != 0U &&
            (uint32_t)(now - arm_can_diag.grip.last_feedback_ms) <= 100U;

        /* 无力档只撤销夹持力，不主动失能，也不在此档补使能。
           即使没有反馈也重复发零输出，覆盖上一条夹持目标。 */
        if (!fresh || arm_can_diag.grip.status != 1U || arm_behaviour != ARM_CUSTOM_ANGLE ||
            arm_control.Arm_rc_ctrl == NULL || !arm_ctrl_is_online())
        {
            load_cancel();
            ctrl_key_init = 0U;
        }
        if (arm_behaviour == ARM_ZERO_FORCE || arm_control.Arm_rc_ctrl == NULL)
        {
            if (closing) interrupted = 1U;
            grip_diag.assist = 0.0f;
            DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            vTaskDelay(10);
            continue;
        }
        /* 仅在收到明确的失能状态时补使能。无回包或故障时不下发夹持目标。 */
        if (!fresh || arm_can_diag.grip.status != 1U)
        {
            if (closing) interrupted = 1U;
            if (fresh && arm_can_diag.grip.status == 0U && (uint32_t)(now - last_cmd) >= 100U)
            {
                DMM_enable_motor_mode(CAN_jiazhua_MOTOR_ID, MIT_MODE);
                last_cmd = now;
            }
            vTaskDelay(10);
            continue;
        }
        jiazhua_choose(&control_angle);

        /* 目标限幅：夹爪行程 [全闭, 全开]，超出截断 */
        control_angle = gripper_limit(control_angle);
        gripper_send(control_angle, now);
        vTaskDelay(10);
    }
}

static void jiazhua_choose(volatile fp32 *add_angle)
{
    if (!add_angle) return;
    if (arm_control.Arm_rc_ctrl == NULL) return;

    // 自定义控制器模式：夹爪由控制器上的按键控制
    //   F1 端 Key_task() 是个自锁按键，值 0/1 放在帧内 JIAzhuan_state 字段里。
    //   这里做"变化沿"判断：按键状态每翻转一次，夹爪就在 开/合 之间切换一次，
    //   这样上电状态不确定、按键按住不放都不会出错。
    const uint8_t was_closed = gripper_state == JIAZHUA_CLOSE;
    if (arm_behaviour == ARM_CUSTOM_ANGLE && arm_control.arm_ctrl != NULL && arm_ctrl_is_online())
    {
        static uint16_t last_ctrl_key = 0;
        const uint32_t epoch = hand_load_sample >> 8;
        if (ctrl_epoch != epoch) { ctrl_epoch = epoch; ctrl_key_init = 0U; }
        uint16_t ctrl_key = arm_control.arm_ctrl->joint_data.JIAzhuan_state;

        if (!ctrl_key_init)
        {
            last_ctrl_key = ctrl_key;
            ctrl_key_init = 1;
        }
        else if (ctrl_key != last_ctrl_key)
        {
            last_ctrl_key = ctrl_key;
            gripper_state = (gripper_state == JIAZHUA_OPEN) ? JIAZHUA_CLOSE : JIAZHUA_OPEN;
        }
    }

    uint16_t key = arm_control.Arm_rc_ctrl->key.v;

    if (key & KEY_PRESSED_OFFSET_C||arm_control.Arm_rc_ctrl->custom_r)//按下左键停止
        gripper_state = JIAZHUA_OPEN;
    else if (key & KEY_PRESSED_OFFSET_F||arm_control.Arm_rc_ctrl->custom_l)
        gripper_state = JIAZHUA_CLOSE;
    else if (key & KEY_PRESSED_OFFSET_B)
        gripper_state = JIAZHUA_INIT;

    /* 负载中禁止误开。先支撑头部再按 PB13 卸载，斜坡归零后重新按 PB12。
       PB12 翻转沿已消费，不能在卸载结束后补执行。无力档仍优先。 */
    if (was_closed && (arm_load.requested || arm_load.ratio > 0.0f))
        gripper_state = JIAZHUA_CLOSE;

    if (gripper_state == JIAZHUA_OPEN)
        *add_angle = open_angle;
    else if (gripper_state == JIAZHUA_CLOSE)
        *add_angle = close_angle;
    else
        *add_angle = init_angle;
}
