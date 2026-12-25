# -*- coding: utf-8 -*-
"""照搬步兵 shoot.c trigger_motor_turn_back 的卡滞反转与恢复供弹逻辑。
只改 feed_speed_debug.c/.h，保持 GBK + CRLF 字节级格式。"""
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

def P(s):
    return s.replace('\n', '\r\n').encode('gbk')

def patch(path, pairs):
    full = os.path.join(ROOT, path)
    b = open(full, 'rb').read()
    for old, new in pairs:
        o, n = P(old), P(new)
        cnt = b.count(o)
        assert cnt == 1, (path, cnt, old[:60])
        b = b.replace(o, n)
    open(full, 'wb').write(b)
    print(path, 'size', len(b), 'CRLF', b.count(b'\r\n'), 'LF', b.count(b'\n'))

patch('application/feed_speed_debug.h', [
(
"""extern volatile uint32_t feed_dbg_period_ms;    /* MIT 帧发送周期 ms, 2~50 */
""",
"""extern volatile uint32_t feed_dbg_period_ms;    /* MIT 帧发送周期 ms, 2~50 */
/* 卡滞自动反转并恢复供弹：照搬步兵 shoot.c 的 trigger_motor_turn_back。 */
extern volatile uint8_t  feed_dbg_rev_en;       /* 1=卡滞后自动反转并恢复(默认), 0=只检测不干预 */
extern volatile uint32_t feed_dbg_block_ms_set; /* 判卡滞的连续低速时间 ms, 默认1400(步兵700次x2ms) */
extern volatile uint32_t feed_dbg_rev_ms;       /* 反转持续时间 ms, 默认1000(步兵500次x2ms) */
extern volatile float    feed_dbg_rev_ratio;    /* 反转速度/供弹速度, 默认1.0(步兵直接取负) */
"""
),
(
"""    float    cmd_speed;   /* 实际下发的目标转速(限幅后) */
""",
"""    float    cmd_speed;   /* 限幅后的设定目标转速 rad/s */
"""
),
(
"""    float    cmd_rpm;     /* 实际下发的目标转速 r/min */
""",
"""    float    cmd_rpm;     /* 限幅后的设定目标转速 r/min */
"""
),
(
"""    uint8_t blocked;      /* 1=疑似卡滞，只提示，不干预电机 */
""",
"""    uint8_t blocked;      /* 1=疑似卡滞，供反转状态机触发 */
    /* 以下为反转恢复诊断，结构体后段追加，已有成员偏移不变。 */
    uint8_t  rev_state;   /* 0=正常方向供弹, 1=反转中 */
    uint32_t rev_ms;      /* 本次反转已持续 ms */
    uint32_t rev_count;   /* 累计自动反转次数 */
    float    out_speed;   /* 实际下发目标 rad/s, 反转时为负 */
    float    out_rpm;     /* 实际下发目标 r/min, 反转时为负 */
"""
),
(
"""   与点动互斥：feed_diag.cmd 非 0 或 feed_diag.state 非 FEED_IDLE 时立即失能退出。
""",
"""   与点动互斥：feed_diag.cmd 非 0 或 feed_diag.state 非 FEED_IDLE 时立即失能退出。
   卡滞时按步兵逻辑自动反转一段时间再恢复供弹，可用 feed_dbg_rev_en 关闭。
"""),
])

patch('application/feed_speed_debug.c', [
(
"""volatile uint32_t feed_dbg_period_ms   = 5U;
""",
"""volatile uint32_t feed_dbg_period_ms   = 5U;
/* 反转恢复：默认参数与步兵 shoot.h(BLOCK_TIME 700 / REVERSE_TIME 500, 2ms周期)一致。 */
volatile uint8_t  feed_dbg_rev_en       = 1U;
volatile uint32_t feed_dbg_block_ms_set = FEED_BLOCK_MS;
volatile uint32_t feed_dbg_rev_ms       = 1000U;
volatile float    feed_dbg_rev_ratio    = 1.0f;
"""
),
(
"""static uint32_t raw_enable_ms = 0U;
static uint8_t  raw_on = 0U;
""",
"""static uint32_t raw_enable_ms = 0U;
static uint8_t  raw_on = 0U;
static uint32_t rev_start_ms = 0U;
static uint8_t  rev_active = 0U;
"""
),
(
"""#define RPM_PER_RADPS   (60.0f / 6.28318531f)
""",
"""#define RPM_PER_RADPS   (60.0f / 6.28318531f)
#define FEED_BLOCK_MS   1400U      /* 步兵 BLOCK_TIME 700次 x 2ms 的默认换算 */
"""
),
(
"""/* 仅做卡滞诊断，不改变输出。用毫秒计时，不依赖调试任务周期。
 * 原步兵为 700 次，按 2 ms 估算 1400 ms。低速指令时阈值随目标缩小。
 * 只累计新反馈样本间的时间，不把掉线或未使能当作卡滞。 */
#define FEED_BLOCK_MS 1400U
""",
"""/* 卡滞检测本身不改变输出，由后面的反转状态机消费。用毫秒计时，不依赖任务周期。
 * 原步兵为 700 次，按 2 ms 估算 1400 ms。低速指令时阈值随目标缩小。
 * 只累计新反馈样本间的时间，不把掉线或未使能当作卡滞。 */
"""
),
(
"""    int dir = target > 0.0f ? 1 : -1;
    float limit = fabsf(target) * 0.25f;
""",
"""    int dir = target > 0.0f ? 1 : -1;
    uint32_t block_limit = clampu(feed_dbg_block_ms_set, 100U, 60000U);
    float limit = fabsf(target) * 0.25f;
"""
),
(
"""            if (feed_dbg.block_ms >= FEED_BLOCK_MS) {
                feed_dbg.block_ms = FEED_BLOCK_MS;
""",
"""            if (feed_dbg.block_ms >= block_limit) {
                feed_dbg.block_ms = block_limit;
"""
),
(
"""    feed_dbg.reason = reason;
    state = DBG_STOP;
    prev_count = feed_diag.count;
""",
"""    feed_dbg.reason = reason;
    rev_active = 0U;
    feed_dbg.rev_state = 0U;
    feed_dbg.rev_ms = 0U;
    state = DBG_STOP;
    prev_count = feed_diag.count;
"""
),
(
"""    last_time = now;
}

void feed_speed_debug_tick(uint32_t now)
""",
"""    last_time = now;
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
"""
),
(
"""    float target, kd, ff, limit, guard;
    uint32_t period;
    uint8_t want;
""",
"""    float target, kd, ff, limit, guard, out, ff_out;
    uint32_t period;
    uint8_t want, active;
"""
),
(
"""    feed_dbg.state = state;
    feed_dbg.cmd_speed = target;
""",
"""    /* 先按用户目标判卡滞，再由反转状态机给出实际下发目标。
       最终夹到 V_MAX，因为 float_to_uint 自身不限幅，超量程会让 12 位回绕。 */
    active = (feed_dbg_raw || (state == DBG_RUN && feed_dbg_en && !raw_on)) ? 1U : 0U;
    out = clampf(feed_reverse_target(now, target, active), -p->V_MAX, p->V_MAX);
    ff_out = feed_dbg.rev_state ? -ff : ff;
    feed_dbg.out_speed = out;
    feed_dbg.out_rpm = out * RPM_PER_RADPS;
    feed_dbg.state = state;
    feed_dbg.cmd_speed = target;
"""
),
(
"""            if (dbg_speed_frame(target, kd, ff)) ++feed_dbg.frames;
""",
"""            if (dbg_speed_frame(out, kd, ff_out)) ++feed_dbg.frames;
"""
),
(
"""    if (raw_on) {
        raw_on = 0U;
        state = DBG_OFF;
        dbg_mode(0xFD);
    }
""",
"""    if (raw_on) {
        raw_on = 0U;
        rev_active = 0U;
        state = DBG_OFF;
        dbg_mode(0xFD);
    }
"""
),
(
"""        if (!dbg_speed_frame(target, kd, ff)) dbg_stop(4U, now);
""",
"""        if (!dbg_speed_frame(out, kd, ff_out)) dbg_stop(4U, now);
"""
),
])
