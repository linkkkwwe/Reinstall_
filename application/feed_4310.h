#ifndef FEED_4310_H
#define FEED_4310_H
#include "DMMotor.h"

/* CAN2 上独立的 DM4310，ID 与电机助手中的 ID / Master ID 对应。 */
#define FEED_ID  0x07U
#define FEED_RX  0x17U
typedef enum { FEED_IDLE, FEED_WAIT, FEED_JOG, FEED_STOP } feed_state_t;
typedef struct {
    int32_t cmd;       /* Watch 一次写入：1 正向、-1 反向、2 停止。自动清零。 */
    feed_state_t state;
    uint32_t count, bad, age_ms, tx_fail;
    uint8_t online, reason; /* 0正常 1拒绝 2等使能超时 3反馈异常 4发送失败 5超出点动范围 */
    DMMotor_measure_t motor;
} feed_diag_t;
extern volatile feed_diag_t feed_diag;
void feed_receive(const uint8_t *data, uint8_t len, uint32_t stamp);
void feed_tick(uint32_t now);
#endif
