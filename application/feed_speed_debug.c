#include "feed_speed_debug.h"
#include "feed_4310.h"
#include "wheel_bench.h"
#include "DMMotor.h"
#include "dm_motor_drv.h"
#include "math.h"

extern const DMMotor_Params_t *get_motor_params(uint8_t motor_id);

#define DBG_OFF      0U
#define DBG_WAIT_EN  1U
#define DBG_RUN      2U
#define DBG_STOP     3U
#define DBG_RAW      4U

#define MAX_AGE_MS      50U
#define TEMP_LIMIT      55.0f
#define RPM_PER_RADPS   (60.0f / 6.28318531f)
#define FEED_BLOCK_MS   1400U      /* 步兵 BLOCK_TIME 700次 x 2ms 的默认换算 */

/* ---- Watch 可写，改完下一帧生效 ---- */
volatile uint8_t  feed_dbg_en          = 0U;
volatile float    feed_dbg_speed       = 0.0f;
volatile float    feed_dbg_rpm_set    = 0.0f;
volatile uint8_t  feed_dbg_use_rpm    = 1U;
volatile uint8_t  feed_dbg_raw        = 0U;
volatile float    feed_dbg_kd          = 0.25f;
volatile float    feed_dbg_ff          = 0.0f;
volatile float    feed_dbg_speed_limit = 8.0f;
volatile float    feed_dbg_vel_guard   = 12.0f;
volatile uint32_t feed_dbg_run_ms      = 3000U;
volatile uint32_t feed_dbg_period_ms   = 5U;
/* 反转恢复：默认参数与步兵 shoot.h(BLOCK_TIME 700 / REVERSE_TIME 500, 2ms周期)一致。 */
volatile uint8_t  feed_dbg_rev_en       = 1U;
volatile uint32_t feed_dbg_block_ms_set = FEED_BLOCK_MS;
volatile uint32_t feed_dbg_rev_ms       = 1000U;
volatile float    feed_dbg_rev_ratio    = 1.0f;

/* ---- Watch 只读诊断 ---- */
volatile feed_spd_dbg_t feed_dbg;

static uint32_t started_ms, wait_ms, last_tx_ms, prev_count;
static uint8_t  state = DBG_OFF;
static uint32_t raw_enable_ms = 0U;
static uint8_t  raw_on = 0U;
static uint32_t rev_start_ms = 0U;
static uint8_t  rev_active = 0U;

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}
static uint32_t clampu(uint32_t x, uint32_t lo, uint32_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* 邮箱满直接拒绝，不进软件队列，避免暂停后命令滞留。 */
static uint8_t dbg_send(uint16_t id, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mailbox;
    h.StdId = id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = len;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) &&
        HAL_CAN_AddTxMessage(&hcan2, &h, data, &mailbox) == HAL_OK) return 1U;
    ++feed_dbg.tx_fail;
    return 0U;
}

static uint8_t dbg_mode(uint8_t cmd)
{
    uint8_t d[8] = {255,255,255,255,255,255,255,cmd};
    return dbg_send(FEED_ID, d, 8U);
}

/* 与 DMM_mit_ctrl 以及 feed_4310.c 的 jog_frame 完全同一套字节布局：
   pos 取中位、kp=0，只给 vel、kd、tor(前馈)。float_to_uint 本身不限幅，
   所以调用前必须先夹到各自量程，否则 12 位会回绕。 */
static uint8_t dbg_speed_frame(float v_des, float kd, float ff)
{
    const DMMotor_Params_t *p = get_motor_params(DM4310_ID);
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint8_t d[8];
    if (!p) return 0U;
    pos_tmp = (uint16_t)float_to_uint(0.0f, p->P_MIN, p->P_MAX, 16);
    vel_tmp = (uint16_t)float_to_uint(v_des, p->V_MIN, p->V_MAX, 12);
    tor_tmp = (uint16_t)float_to_uint(ff, p->T_MIN, p->T_MAX, 12);
    kp_tmp  = 0U;
    kd_tmp  = (uint16_t)float_to_uint(kd, p->KD_MIN, p->KD_MAX, 12);
    d[0] = (uint8_t)(pos_tmp >> 8);
    d[1] = (uint8_t)pos_tmp;
    d[2] = (uint8_t)(vel_tmp >> 4);
    d[3] = (uint8_t)(((vel_tmp & 15U) << 4) | (kp_tmp >> 8));
    d[4] = (uint8_t)kp_tmp;
    d[5] = (uint8_t)(kd_tmp >> 4);
    d[6] = (uint8_t)(((kd_tmp & 15U) << 4) | (tor_tmp >> 8));
    d[7] = (uint8_t)tor_tmp;
    return dbg_send(FEED_ID, d, 8U);
}

/* 一律先发失能帧再等应答，禁止自动重启。 */
static void dbg_stop(uint8_t reason, uint32_t now)
{
    /* 停止后必须显式再次请求，防止超时或反馈恢复自动重启。 */
    feed_dbg_en = 0U;
    feed_dbg.reason = reason;
    rev_active = 0U;
    feed_dbg.rev_state = 0U;
    feed_dbg.rev_ms = 0U;
    state = DBG_STOP;
    prev_count = feed_diag.count;
    last_tx_ms = now;
    dbg_mode(0xFD);
}

/* 卡滞检测本身不改变输出，由后面的反转状态机消费。用毫秒计时，不依赖任务周期。
 * 原步兵为 700 次，按 2 ms 估算 1400 ms。低速指令时阈值随目标缩小。
 * 只累计新反馈样本间的时间，不把掉线或未使能当作卡滞。 */
static void feed_check_block(uint32_t now, uint8_t source, float target)
{
    static uint32_t last_count, last_time;
    static uint8_t tracking, last_source;
    static int last_dir;
    int dir = target > 0.0f ? 1 : -1;
    uint32_t block_limit = clampu(feed_dbg_block_ms_set, 100U, 60000U);
    float limit = fabsf(target) * 0.25f;
    if (limit > 1.0f) limit = 1.0f;

    if (!source || !(fabsf(target) >= 0.1f) || feed_diag.motor.err != 1U ||
        !feed_diag.online || feed_diag.age_ms > MAX_AGE_MS ||
        last_source != source || dir != last_dir || now-last_time > MAX_AGE_MS) {
        tracking = 0U;
        feed_dbg.block_ms = 0U;
        feed_dbg.blocked = 0U;
        last_source = source;
        last_dir = dir;
        last_count = feed_diag.count;
        last_time = now;
        return;
    }
    if (last_count == feed_diag.count) return;
    last_count = feed_diag.count;
    if (fabsf(feed_diag.motor.vel) < limit) {
        if (tracking && !feed_dbg.blocked) {
            feed_dbg.block_ms += now-last_time;
            if (feed_dbg.block_ms >= block_limit) {
                feed_dbg.block_ms = block_limit;
                feed_dbg.blocked = 1U;
                ++feed_dbg.block_count;
            }
        }
        tracking = 1U;
    } else {
        tracking = 0U;
        feed_dbg.block_ms = 0U;
        feed_dbg.blocked = 0U;
    }
    last_time = now;
}

/* 照搬步兵 shoot.c 的 trigger_motor_turn_back：
   低速累计到 BLOCK_TIME 后把目标取反持续 REVERSE_TIME，再清累计恢复原方向供弹。
   原代码按 2ms 任务周期计数，这里统一用毫秒，不依赖调试任务周期。
   只在连续转速接管期间生效，关掉开关或停机立刻回到原方向。 */
static float feed_reverse_target(uint32_t now, float target, uint8_t active)
{
    float out = target;
    if (!feed_dbg_rev_en || !active || fabsf(target) < 0.1f) {
        rev_active = 0U;
        feed_dbg.rev_state = 0U;
        feed_dbg.rev_ms = 0U;
        return out;
    }
    if (!rev_active && feed_dbg.blocked) {
        rev_active = 1U;
        rev_start_ms = now;
        ++feed_dbg.rev_count;
    }
    if (rev_active) {
        feed_dbg.rev_ms = now - rev_start_ms;
        if (feed_dbg.rev_ms >= clampu(feed_dbg_rev_ms, 10U, 60000U)) {
            /* 反转结束：清掉卡滞累计，恢复原方向供弹。 */
            rev_active = 0U;
            feed_dbg.rev_state = 0U;
            feed_dbg.rev_ms = 0U;
            feed_dbg.blocked = 0U;
            feed_dbg.block_ms = 0U;
        } else {
            feed_dbg.rev_state = 1U;
            out = -target * clampf(feed_dbg_rev_ratio, 0.1f, 2.0f);
        }
    }
    return out;
}

void feed_speed_debug_tick(uint32_t now)
{
    const DMMotor_Params_t *p = get_motor_params(DM4310_ID);
    const volatile DMMotor_measure_t *m = &feed_diag.motor;
    float target, kd, ff, limit, guard, out, ff_out;
    uint32_t period;
    uint8_t want, active;
    if (!p) return;

    limit = clampf(feed_dbg_speed_limit, 0.0f, p->V_MAX);
    if (feed_dbg_use_rpm) {
        target = feed_dbg_rpm_set / RPM_PER_RADPS;   /* r/min -> rad/s */
    } else {
        target = feed_dbg_speed;                      /* 备用 rad/s 入口 */
    }
    target = clampf(target, -p->V_MAX, p->V_MAX);
    if (!feed_dbg_raw) target = clampf(target, -limit, limit);
    kd    = clampf(feed_dbg_kd, p->KD_MIN, p->KD_MAX);
    ff    = clampf(feed_dbg_ff, p->T_MIN, p->T_MAX);
    guard = clampf(feed_dbg_vel_guard, 0.0f, p->V_MAX);
    period = clampu(feed_dbg_period_ms, 2U, 50U);

    /* 诊断回填：feed_diag.motor 由 CAN_RxBuf_Process 的 FEED_RX 分支更新。 */
    feed_check_block(now, feed_dbg_raw ? DBG_RAW :
        ((state == DBG_RUN && feed_dbg_en && !raw_on) ? DBG_RUN : DBG_OFF), target);
    /* 先按用户目标判卡滞，再由反转状态机给出实际下发目标。
       最终夹到 V_MAX，因为 float_to_uint 自身不限幅，超量程会让 12 位回绕。 */
    active = (feed_dbg_raw || (state == DBG_RUN && feed_dbg_en && !raw_on)) ? 1U : 0U;
    out = clampf(feed_reverse_target(now, target, active), -p->V_MAX, p->V_MAX);
    ff_out = feed_dbg.rev_state ? -ff : ff;
    feed_dbg.out_speed = out;
    feed_dbg.out_rpm = out * RPM_PER_RADPS;
    feed_dbg.state = state;
    feed_dbg.cmd_speed = target;
    feed_dbg.cmd_kd = kd;
    feed_dbg.cmd_ff = ff;
    feed_dbg.vel = m->vel;
    feed_dbg.tor = m->tor;
    feed_dbg.err = target - m->vel;
    feed_dbg.rpm = m->vel * RPM_PER_RADPS;
    feed_dbg.cmd_rpm = target * RPM_PER_RADPS;
    feed_dbg.err_rpm = feed_dbg.cmd_rpm - feed_dbg.rpm;
    feed_dbg.remaining_ms = (state == DBG_RUN && feed_dbg_run_ms &&
                             now - started_ms < feed_dbg_run_ms)
                            ? (feed_dbg_run_ms - (now - started_ms)) : 0U;

    /* ---- 最简"只管转"模式：跳过全部门禁/超时/飞车/温度/互斥 ----
       用独立开关 feed_dbg_raw，不看 feed_dbg_en（wheel_bench_tick 每拍会清它）。
       只保留 V_MAX/KD/T 量程限幅，因为 float_to_uint 无限幅会让 12 位回绕。 */
    if (feed_dbg_raw) {
        /* 让 feed_tick 停在 IDLE 只发只读查询，不再抢发失能帧；
           feed_dbg.state 非零同时挡住 wheel_bench 与点动启动。 */
        feed_diag.state = FEED_IDLE;
        if (!raw_on) {
            raw_on = 1U;
            state = DBG_OFF;
            feed_dbg.frames = 0U;
            raw_enable_ms = last_tx_ms = now;
            dbg_mode(0xFC);                 /* 使能一次，不等应答 */
        } else if (now - raw_enable_ms >= 100U) {
            raw_enable_ms = now;
            dbg_mode(0xFC);                 /* 兜底补使能 */
        }
        feed_dbg.state = DBG_RAW;
        feed_dbg.reason = 0U;
        if (now - last_tx_ms >= period) {
            last_tx_ms = now;
            if (dbg_speed_frame(out, kd, ff_out)) ++feed_dbg.frames;
        }
        return;
    }
    if (raw_on) {
        raw_on = 0U;
        rev_active = 0U;
        state = DBG_OFF;
        dbg_mode(0xFD);
    }

    /* 与原点动互斥：点动 cmd 被写入或点动状态机不在 IDLE，本模块立即退出。
       online/age_ms/state 取自 feed_tick 上一拍的结果，滞后 1ms，不影响保护。 */
    want = (wheel_diag.state == WHEEL_IDLE && feed_dbg_en == 1U && feed_diag.state == FEED_IDLE &&
            feed_diag.cmd == 0 && feed_diag.online != 0U &&
            feed_diag.age_ms <= MAX_AGE_MS) ? 1U : 0U;

    if (state == DBG_STOP) {
        feed_dbg_en = 0U;
        if (feed_diag.online && feed_diag.count != prev_count && m->err == 0U)
            state = DBG_OFF;
        else if (now - last_tx_ms >= 20U) {
            last_tx_ms = now;
            dbg_mode(0xFD);
        }
        return;
    }

    if (state == DBG_OFF) {
        if (!want) { feed_dbg_en = 0U; return; }
        if (m->err != 0U || m->T_Mos >= TEMP_LIMIT || m->T_Rotor >= TEMP_LIMIT) {
            feed_dbg_en = 0U;
            feed_dbg.reason = 1U;   /* 条件不满足，保持 OFF 等待，不使能 */
            return;
        }
        feed_dbg.reason = 0U;
        feed_dbg.frames = 0U;
        started_ms = wait_ms = last_tx_ms = now;
        prev_count = feed_diag.count;
        if (!dbg_mode(0xFC)) { dbg_stop(4U, now); return; }
        state = DBG_WAIT_EN;
        return;
    }

    /* WAIT_EN / RUN 共用检查 */
    if (!want) { dbg_stop(0U, now); return; }
    if (m->err > 1U || m->T_Mos >= TEMP_LIMIT || m->T_Rotor >= TEMP_LIMIT) {
        dbg_stop(3U, now); return;
    }

    if (state == DBG_WAIT_EN) {
        if (now - wait_ms >= 40U) { dbg_stop(2U, now); return; }
        if (feed_diag.count == prev_count || m->err != 1U) return;
        state = DBG_RUN;
        started_ms = now;
    }

    if (m->err != 1U) { dbg_stop(3U, now); return; }
    if (fabsf(m->vel) > guard) { dbg_stop(6U, now); return; }
    if (feed_dbg_run_ms && now - started_ms >= feed_dbg_run_ms) {
        dbg_stop(5U, now); return;
    }
    if (now - last_tx_ms >= period) {
        last_tx_ms = now;
        if (!dbg_speed_frame(out, kd, ff_out)) dbg_stop(4U, now);
        else ++feed_dbg.frames;
    }
}
