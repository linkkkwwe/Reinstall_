#include "feed_4310.h"
#include "wheel_bench.h"
#include "feed_speed_debug.h"
#include "dm_motor_drv.h"
#include <math.h>

/* 只做电机脱开机构后的空载点动。调试器暂停时软件计时也会停止，
   必须先在驱动器设置并验证独立通信超时停机。禁止带动力打断点。 */
#define JOG_MS     150U
#define JOG_SPEED  0.5f     /* 电机输出轴 rad/s */
#define JOG_KD     0.25f
#define MAX_AGE    50U
extern const DMMotor_Params_t *get_motor_params(uint8_t motor_id);
volatile feed_diag_t feed_diag;
static uint32_t last_rx, last_tx, started, previous_count;
static float origin, speed;
static uint8_t seen;

void feed_receive(const uint8_t *data, uint8_t len, uint32_t stamp)
{
    /* 与 J1 共用同型号量程，绝不把 7 作为原机械臂参数表的下标。 */
    const DMMotor_Params_t *p = get_motor_params(DM4310_ID);
    DMMotor_measure_t m = {0};
    if (!p || len != 8U || (data[0] & 15U) != FEED_ID) {
        ++feed_diag.bad;
        return;
    }
    get_DMMotor_measure(&m, data);
    m.pos = uint_to_float(m.pos_int, p->P_MIN, p->P_MAX, 16);
    m.vel = uint_to_float(m.vel_int, p->V_MIN, p->V_MAX, 12);
    m.tor = uint_to_float(m.tor_int, p->T_MIN, p->T_MAX, 12);
    feed_diag.motor = m;
    last_rx = stamp;
    seen = 1U;
    ++feed_diag.count;
    if (m.err > 1U && feed_diag.state != FEED_IDLE) {
        feed_diag.reason = 3U;
        feed_diag.state = FEED_STOP;
    }
}

/* 仅由现有 CAN 消费任务调用。邮箱满直接拒绝，避免点动命令滞留软件队列。 */
static uint8_t send_now(uint16_t id, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mailbox;
    h.StdId = id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = len;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) &&
        HAL_CAN_AddTxMessage(&hcan2, &h, data, &mailbox) == HAL_OK) return 1U;
    ++feed_diag.tx_fail;
    return 0U;
}

static uint8_t mode_frame(uint8_t cmd)
{
    uint8_t d[8] = {255,255,255,255,255,255,255,cmd};
    return send_now(FEED_ID, d, 8U);
}

static uint8_t jog_frame(void)
{
    const DMMotor_Params_t *p = get_motor_params(DM4310_ID);
    /* MIT：位置增益和前馈力矩为零，只给低速和阻尼。 */
    uint16_t v = float_to_uint(speed, p->V_MIN, p->V_MAX, 12);
    uint16_t kd = float_to_uint(JOG_KD, p->KD_MIN, p->KD_MAX, 12);
    uint8_t d[8] = {0x7F,0xFF,v>>4,(v&15U)<<4,0,kd>>4,((kd&15U)<<4)|7U,0xFF};
    return send_now(FEED_ID,d,8U);
}

static void stop_jog(uint8_t reason, uint32_t now)
{
    feed_diag.reason = reason;
    feed_diag.state = FEED_STOP;
    previous_count = feed_diag.count;
    last_tx = now;
    mode_frame(0xFD);
}

void feed_tick(uint32_t now)
{
    int32_t cmd = feed_diag.cmd;
    const volatile DMMotor_measure_t *m = &feed_diag.motor;
    if (cmd) feed_diag.cmd = 0;
    feed_diag.age_ms = seen ? now-last_rx : 0xFFFFFFFFU;
    if (feed_diag.age_ms > MAX_AGE) seen = 0U;
    feed_diag.online = seen;
    if (cmd == 2) { stop_jog(0,now); return; }

    if (feed_diag.state == FEED_STOP) {
        /* 等失能应答，禁止自动重启。 */
        if (seen && feed_diag.count != previous_count && m->err == 0U)
            feed_diag.state = FEED_IDLE;
        else if (now-last_tx >= 20U) {
            last_tx = now;
            mode_frame(0xFD);
        }
        return;
    }
    if (feed_diag.state == FEED_IDLE) {
        if (!cmd) {
            if (now-last_tx >= 25U && (!seen || feed_diag.age_ms >= 25U)) {
                uint8_t read_only[4] = {FEED_ID,0,0xCC,0};
                send_now(0x7FFU,read_only,4U);
                last_tx = now;
            }
            return;
        }
        /* 再检查一次，防止 Watch 在任务分流后写入点动。 */
        if (wheel_diag.state != WHEEL_IDLE || feed_dbg.state || feed_dbg_en ||
            (cmd != 1 && cmd != -1) || !seen || m->err != 0U ||
            fabsf(m->vel) > 0.1f || m->T_Mos >= 55 || m->T_Rotor >= 55) {
            feed_diag.reason = 1U;
            return;
        }
        speed = cmd * JOG_SPEED;
        origin = m->pos;
        started = last_tx = now;
        previous_count = feed_diag.count;
        feed_diag.reason = 0;
        if (!mode_frame(0xFC)) { stop_jog(4,now); return; }
        feed_diag.state = FEED_WAIT;
        return;
    }
    if (!seen || m->err > 1 || m->T_Mos >= 55 || m->T_Rotor >= 55) {
        stop_jog(3,now); return;
    }
    if (fabsf(m->pos-origin) > 0.10f || fabsf(m->vel)>1.0f) {
        stop_jog(5,now); return;
    }
    if (feed_diag.state == FEED_WAIT) {
        if (now-started >= 40U) {stop_jog(2,now);return;}
        if (feed_diag.count == previous_count || m->err != 1U) return;
        feed_diag.state = FEED_JOG;
        started = now;
    }
    if (m->err != 1U) {stop_jog(3,now);return;}
    if (now-started >= JOG_MS) {stop_jog(0,now);return;}
    if (now-last_tx >= 5U) {
        last_tx = now;
        if (!jog_frame()) stop_jog(4,now);
    }
}
