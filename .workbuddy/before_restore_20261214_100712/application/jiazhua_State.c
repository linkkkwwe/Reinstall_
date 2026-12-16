#include "jiazhua_State.h"

/* 夹爪只处理按键和角度。使能、失能、限速和发送统一归 arm_task 管理。 */
uint8_t gripper_state = JIAZHUA_INIT;
static uint16_t last_hand_key, last_rc_key;
static const fp32 open_angle = -0.88f;   // 原全开 -0.82，离开硬止挡
static const fp32 close_angle = -1.77f;

void jiazhua_reset(uint16_t hand_key, uint16_t rc_key)
{
    gripper_state = JIAZHUA_INIT;
    last_hand_key = hand_key;
    last_rc_key = rc_key;
}

/* PB12 为主手自锁按键，每次翻转只触发一次。上电和接管时不执行已有键值。 */
uint8_t jiazhua_choose(uint16_t hand_key, uint16_t rc_key, fp32 *angle)
{
    uint16_t pressed = rc_key & (uint16_t)~last_rc_key;
    uint8_t toggle = (hand_key != last_hand_key);
    last_hand_key = hand_key;
    last_rc_key = rc_key;

    if ((rc_key & KEY_PRESSED_OFFSET_C) && (rc_key & KEY_PRESSED_OFFSET_F))
        return 0U;
    if (pressed & KEY_PRESSED_OFFSET_C)
        gripper_state = JIAZHUA_OPEN;
    else if (pressed & KEY_PRESSED_OFFSET_F)
        gripper_state = JIAZHUA_CLOSE;
    else if (toggle)
        gripper_state = (gripper_state == JIAZHUA_OPEN) ? JIAZHUA_CLOSE : JIAZHUA_OPEN;
    else
        return 0U;

    *angle = (gripper_state == JIAZHUA_OPEN) ? open_angle : close_angle;
    joint_angle_set.JIAzhuan_set_angle = *angle;
    return 1U;
}
