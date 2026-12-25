#include "wheel_bench.h"
#include "feed_4310.h"
#include "feed_speed_debug.h"
#include "pid.h"
#include "can.h"

/* 独立空载检查，不接遥控器。转速均为电机转子反馈，非减速输出轴。 */
#define STEP_MS 5U
#define TEST_MS 500U
#define FRESH_MS 50U
#define STOP_RPM 20
#define TEST_RPM 120
#define LIMIT_RPM 240
#define LIMIT_CURRENT 600.0f
#define LIMIT_TEMP 55U

volatile wheel_diag_t wheel_diag;
static uint32_t rx_at[2], start_ms, last_ms;
static uint8_t fresh[2], zeros, stopped;
static pid_type_def speed_pid;
static const fp32 gains[3]={3.0f,0.04f,0.0f};

void wheel_receive(uint32_t id, const uint8_t *data, uint8_t len, uint32_t stamp)
{
    unsigned i;
    motor_measure_t m;
    volatile wheel_feedback_t *w;
    if (id!=CAN_3508_M1_ID && id!=CAN_3508_M2_ID) return;
    i=id-CAN_3508_M1_ID;
    w=i ? &wheel_diag.right : &wheel_diag.left;
    if (len!=8U || data[0]>=32U) {
        ++w->bad;
        fresh[i]=0U;
        return;
    }
    m=w->motor;
    get_motor_measure(&m,data);
    w->motor=m;
    rx_at[i]=stamp;
    fresh[i]=1U;
    ++w->count;
}

static void update_age(volatile wheel_feedback_t *w, unsigned i, uint32_t now)
{
    w->age_ms=fresh[i] ? now-rx_at[i] : 0xFFFFFFFFU;
    if (w->age_ms>FRESH_MS) fresh[i]=0U;
    w->online=fresh[i];
}

static uint8_t moving(int rpm,int limit)
{
    return rpm>limit || rpm< -limit;
}

/* 只有 CAN 任务直接提交本次指令。邮箱满时不把旧电流排队重发。 */
static int submit(int16_t left,int16_t right)
{
    CAN_TxHeaderTypeDef h={0};
    uint32_t box;
    uint8_t data[8]={(uint16_t)left>>8,(uint8_t)left,
                     (uint16_t)right>>8,(uint8_t)right,0,0,0,0};
    h.StdId=CAN_CHASSIS_ALL_ID; /* 同一个 0x200，但底盘在 CAN2 */
    h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) ||
        HAL_CAN_AddTxMessage(&hcan1,&h,data,&box)!=HAL_OK) {
        ++wheel_diag.tx_fail;
        return 0;
    }
    ++wheel_diag.tx_ok;
    return 1;
}

static void stop_wheel(uint8_t reason)
{
    wheel_diag.state=WHEEL_STOP;
    wheel_diag.reason=reason;
    wheel_diag.current=wheel_diag.target_rpm=0;
    wheel_diag.remaining_ms=0;
    PID_clear(&speed_pid);
    zeros=stopped=0;
}

static uint8_t fault(unsigned selected)
{
    const volatile wheel_feedback_t *w=selected ? &wheel_diag.right : &wheel_diag.left;
    const volatile wheel_feedback_t *other=selected ? &wheel_diag.left : &wheel_diag.right;
    if (!w->online || !other->online) return 1;
    if (w->motor.temperate>=LIMIT_TEMP || other->motor.temperate>=LIMIT_TEMP) return 2;
    if (moving(w->motor.speed_rpm,LIMIT_RPM) || moving(other->motor.speed_rpm,STOP_RPM)) return 3;
    if (feed_diag.state!=FEED_IDLE || feed_dbg.state || feed_diag.cmd || feed_dbg_en ||
        (feed_diag.online && (feed_diag.motor.err!=0 || feed_diag.motor.vel>0.1f ||
         feed_diag.motor.vel< -0.1f))) return 4;
    return 0;
}

void wheel_bench_tick(uint32_t now)
{
    int32_t cmd=wheel_diag.cmd;
    uint8_t reason;
    unsigned right;
    int16_t rpm;
    if (cmd) wheel_diag.cmd=0;
    update_age(&wheel_diag.left,0,now);
    update_age(&wheel_diag.right,1,now);
    if (cmd==-1) {
        feed_dbg_en=0;
        feed_diag.cmd=2;
        stop_wheel(6);
    }
    if (feed_dbg_en && feed_diag.cmd && feed_diag.cmd!=2) {
        feed_dbg_en=0;
        feed_diag.cmd=2;
        wheel_diag.reason=4;
    }
    if (wheel_diag.state==WHEEL_IDLE) {
        if (!cmd) {
            /* 惯性未停时不允许新的拨盘调试请求。 */
            if ((wheel_diag.left.online && moving(wheel_diag.left.motor.speed_rpm,STOP_RPM)) ||
                (wheel_diag.right.online && moving(wheel_diag.right.motor.speed_rpm,STOP_RPM))) {
                feed_dbg_en=0;
                if (feed_diag.cmd!=2) feed_diag.cmd=0;
                if (feed_diag.state==FEED_JOG || feed_diag.state==FEED_WAIT) feed_diag.cmd=2;
            }
            return;
        }
        if (cmd!=1 && cmd!=2) {wheel_diag.reason=7;return;}
        reason=fault(cmd==2);
        if (!reason && (moving(wheel_diag.left.motor.speed_rpm,STOP_RPM) ||
                       moving(wheel_diag.right.motor.speed_rpm,STOP_RPM))) reason=3;
        if (reason) {
            wheel_diag.reason=reason;
            feed_dbg_en=0;
            if (feed_diag.cmd!=2) feed_diag.cmd=0;
            return;
        }
        PID_init(&speed_pid,PID_POSITION,gains,LIMIT_CURRENT,150.0f);
        wheel_diag.state=cmd==1 ? WHEEL_LEFT : WHEEL_RIGHT;
        wheel_diag.reason=0;
        start_ms=now;last_ms=now-STEP_MS;
    }
    if (wheel_diag.state!=WHEEL_STOP) {
        right=wheel_diag.state==WHEEL_RIGHT;
        reason=fault(right);
        if (reason || now-start_ms>=TEST_MS) stop_wheel(reason);
        else if (now-last_ms>=STEP_MS) {
            last_ms=now;
            rpm=right ? wheel_diag.right.motor.speed_rpm : wheel_diag.left.motor.speed_rpm;
            wheel_diag.remaining_ms=TEST_MS-(now-start_ms);
            wheel_diag.target_rpm=TEST_RPM;
            wheel_diag.current=(int16_t)PID_calc(&speed_pid,rpm,TEST_RPM);
            if (!submit(right?0:wheel_diag.current,right?wheel_diag.current:0)) stop_wheel(5);
        }
    }
    if (wheel_diag.state==WHEEL_STOP) {
        feed_dbg_en=0;
        if (feed_diag.cmd!=2) feed_diag.cmd=0;
        if (zeros<3 && submit(0,0)) ++zeros;
        if (zeros>=3 && wheel_diag.left.online && wheel_diag.right.online &&
            !moving(wheel_diag.left.motor.speed_rpm,STOP_RPM) &&
            !moving(wheel_diag.right.motor.speed_rpm,STOP_RPM)) {
            if (++stopped>=60U) wheel_diag.state=WHEEL_IDLE;
        } else stopped=0;
    }
}
