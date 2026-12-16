#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include "struct_typedef.h"
#define JUDGE_MAX_FRAME_LEN 256
typedef struct {
    uint8_t data[JUDGE_MAX_FRAME_LEN];
    uint16_t len;
} judge_frame_msg_t;



// 缓冲区大小（必须 ≥ 21）
#define SBUS_RX_BUF_NUM      256
// 一帧有效数据长度（VT03协议固定21字节）
#define RC_FRAME_LENGTH      21

// DBUS(DR16/DT7) 专用：18字节定长、无帧头无CRC
#define DBUS_RX_BUF_NUM      36
#define DBUS_FRAME_LENGTH    18

// 摇杆值范围
#define RC_CH_VALUE_MIN      364
#define RC_CH_VALUE_OFFSET   1024
#define RC_CH_VALUE_MAX      1684

// 拨杆开关值（与官方协议一致）
#define RC_SW_UP             1
#define RC_SW_MID            3
#define RC_SW_DOWN           2

// 键盘按键掩码（16位，对应官方定义）
#define KEY_PRESSED_OFFSET_W         (1<<0)
#define KEY_PRESSED_OFFSET_S         (1<<1)
#define KEY_PRESSED_OFFSET_A         (1<<2)
#define KEY_PRESSED_OFFSET_D         (1<<3)
#define KEY_PRESSED_OFFSET_SHIFT     (1<<4)
#define KEY_PRESSED_OFFSET_CTRL      (1<<5)
#define KEY_PRESSED_OFFSET_Q         (1<<6)
#define KEY_PRESSED_OFFSET_E         (1<<7)
#define KEY_PRESSED_OFFSET_R         (1<<8)
#define KEY_PRESSED_OFFSET_F         (1<<9)
#define KEY_PRESSED_OFFSET_G         (1<<10)
#define KEY_PRESSED_OFFSET_Z         (1<<11)
#define KEY_PRESSED_OFFSET_X         (1<<12)
#define KEY_PRESSED_OFFSET_C         (1<<13)
#define KEY_PRESSED_OFFSET_V         (1<<14)
#define KEY_PRESSED_OFFSET_B         (1<<15)

/**
 * @brief 遥控器数据结构（兼容原结构，扩展VT03特有字段）
 */
typedef __packed struct
{
    // 摇杆及拨杆（与原结构保持一致）
    __packed struct
    {
        int16_t ch[5];      // ch0~ch3有效，ch4保留
        char s[2];          // DT7 左、右拨杆；VT03 仅 s[0] 有效
    } rc;

    // 鼠标数据
    __packed struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    // 键盘数据
    __packed struct
    {
        uint16_t v;
    } key;

    // VT03扩展字段
    uint8_t  pause_btn;      // 暂停按键
    uint8_t  custom_l;       // 左自定义按键
    uint8_t  custom_r;       // 右自定义按键
    uint8_t  trigger;        // 扳机键
    int16_t  dial;           // 拨轮
} RC_ctrl_t;

/**
 * @brief 初始化遥控器模块（配置DMA并启动接收）
 */
void remote_control_init(void);

/**
 * @brief 获取遥控器数据指针（只读）
 * @return RC_ctrl_t* 结构体指针
 */
const RC_ctrl_t *get_remote_control_point(void);

/* 遥控器在线检测，100ms 内无有效帧视为离线。 */
#define RC_TIMEOUT_MS  100U
uint8_t rc_is_online(void);

// 原子读取遥控数据和最后一次有效帧的时间戳，离线时返回 0 并清空输出。
uint8_t rc_get_snapshot(RC_ctrl_t *out, uint32_t *rx_ms);

#endif
