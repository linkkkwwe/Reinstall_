#ifndef FEED_SPEED_DEBUG_H
#define FEED_SPEED_DEBUG_H
#include <stdint.h>

/* 拨弹盘转速在线调试：Keil Watch 里直接写 feed_dbg_* 变量即可实时改目标转速，
   不需要重新编译。默认 feed_dbg_en=0，本模块完全不接管，
   feed_4310.c 原有的 cmd 点动逻辑一字不改、行为不变。
   与点动互斥：feed_diag.cmd 非 0 或 feed_diag.state 非 FEED_IDLE 时立即失能退出。
   卡滞时按步兵逻辑自动反转一段时间再恢复供弹，可用 feed_dbg_rev_en 关闭。
   调试器暂停时软件计时也停止，务必先在驱动器侧设置并验证独立通信超时停机，
   禁止带动力打断点。 */

/* ---- Watch 可写（改完下一帧即生效） ---- */
extern volatile uint8_t  feed_dbg_en;           /* 0=交还点动, 1=接管为连续转速 */
extern volatile float    feed_dbg_speed;        /* 目标转速 rad/s, 正负换向 */
extern volatile float    feed_dbg_rpm_set;      /* 目标转速 r/min, 正负换向(默认入口) */
extern volatile uint8_t  feed_dbg_use_rpm;      /* 1=用 rpm_set(默认), 0=用 feed_dbg_speed(rad/s) */
extern volatile uint8_t  feed_dbg_raw;          /* 1=最简只管转(跳过全部门禁), 0=完整保护(默认) */
extern volatile float    feed_dbg_kd;           /* MIT 阻尼=速度误差比例增益, 0~5 */
extern volatile float    feed_dbg_ff;           /* 前馈力矩 Nm, 抵消摩擦静差, -10~10 */
extern volatile float    feed_dbg_speed_limit;  /* 目标转速硬限幅 rad/s, 不超过 V_MAX=30 */
extern volatile float    feed_dbg_vel_guard;    /* 实测转速超此值判飞车并失能 rad/s */
extern volatile uint32_t feed_dbg_run_ms;       /* 单次最长运行 ms, 0=不限(不建议) */
extern volatile uint32_t feed_dbg_period_ms;    /* MIT 帧发送周期 ms, 2~50 */
/* 卡滞自动反转并恢复供弹：照搬步兵 shoot.c 的 trigger_motor_turn_back。 */
extern volatile uint8_t  feed_dbg_rev_en;       /* 1=卡滞后自动反转并恢复(默认), 0=只检测不干预 */
extern volatile uint32_t feed_dbg_block_ms_set; /* 判卡滞的连续低速时间 ms, 默认1400(步兵700次x2ms) */
extern volatile uint32_t feed_dbg_rev_ms;       /* 反转持续时间 ms, 默认1000(步兵500次x2ms) */
extern volatile float    feed_dbg_rev_ratio;    /* 反转速度/供弹速度, 默认1.0(步兵直接取负) */

/* ---- Watch 只读诊断 ---- */
typedef struct
{
    uint8_t  state;       /* 0=OFF 1=等待使能应答 2=RUN 3=停机中 4=裸奔 */
    uint8_t  reason;      /* 0主动关/正常 1条件不满足 2等使能超时 3反馈异常 4发送失败 5运行超时 6飞车保护 */
    float    cmd_speed;   /* 限幅后的设定目标转速 rad/s */
    float    cmd_kd;
    float    cmd_ff;
    float    vel;         /* 实测转速 rad/s */
    float    tor;         /* 实测力矩 Nm */
    float    err;         /* 目标 - 实测 */
    float    rpm;         /* 实测转速 r/min */
    uint32_t frames;      /* 已发出的 MIT 速度帧数 */
    uint32_t tx_fail;     /* 邮箱满导致的发送失败数 */
    uint32_t remaining_ms;/* 本次运行剩余时间 */
    float    cmd_rpm;     /* 限幅后的设定目标转速 r/min */
    float    err_rpm;     /* 目标 - 实测, r/min */
    uint32_t block_ms;    /* 连续低速时间，单位 ms */
    uint32_t block_count; /* 卡滞累计次数，同一次只计一次 */
    uint8_t blocked;      /* 1=疑似卡滞，供反转状态机触发 */
    /* 以下为反转恢复诊断，结构体后段追加，已有成员偏移不变。 */
    uint8_t  rev_state;   /* 0=正常方向供弹, 1=反转中 */
    uint32_t rev_ms;      /* 本次反转已持续 ms */
    uint32_t rev_count;   /* 累计自动反转次数 */
    float    out_speed;   /* 实际下发目标 rad/s, 反转时为负 */
    float    out_rpm;     /* 实际下发目标 r/min, 反转时为负 */
} feed_spd_dbg_t;

extern volatile feed_spd_dbg_t feed_dbg;
void feed_speed_debug_tick(uint32_t now);
#endif
