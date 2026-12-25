#ifndef WHEEL_BENCH_H
#define WHEEL_BENCH_H
#include "DJIMotor.h"

/* 台架测试专用。CAN1 同组的 3、4 号槽必须空闲。 */
typedef struct {
    motor_measure_t motor;
    uint32_t count, bad, age_ms;
    uint8_t online;
} wheel_feedback_t;

typedef enum { WHEEL_IDLE, WHEEL_LEFT, WHEEL_RIGHT, WHEEL_STOP } wheel_state_t;
typedef struct {
    int32_t cmd;                /* 1 左轮、2 右轮、-1 全部停止。读取后清零 */
    wheel_state_t state;
    wheel_feedback_t left, right;
    uint32_t tx_ok, tx_fail, remaining_ms;
    int16_t target_rpm, current;
    uint8_t reason;             /* 1 反馈 2 温度 3 转速 4 拨盘占用 5 发送 6 停止 7 输入 */
} wheel_diag_t;
extern volatile wheel_diag_t wheel_diag;
void wheel_receive(uint32_t id, const uint8_t *data, uint8_t len, uint32_t stamp);
void wheel_bench_tick(uint32_t now);
#endif
