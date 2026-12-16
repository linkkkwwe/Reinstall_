#ifndef JIAZHUA_STATE_H
#define JIAZHUA_STATE_H
#include "arm_set_behaviour.h"

#define JIAZHUA_DM4310_KP   2.0f
#define JIAZHUA_DM4310_KD   0.4f
#define GRIPPER_MIN_ANGLE  (-1.93f)
#define GRIPPER_MAX_ANGLE  (-0.82f)
extern uint8_t gripper_state;
void jiazhua_reset(uint16_t hand_key, uint16_t rc_key);
uint8_t jiazhua_choose(uint16_t hand_key, uint16_t rc_key, fp32 *angle);
#endif
