#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include "struct_typedef.h"

#define ARM_FRAME_TOTAL_LENGTH 39
#define ARM_RX_BUF_NUM         40    // 兼容旧接口，实际使用 USART1 的 DMA 双缓冲
#define CONTROLLER_CMD_ID      0x0302
#define ARM_FRAME_HEADER_LEN   5
#define ARM_FRAME_DATA_LEN     30
#define ARM_FRAME_CRC16_LEN    2
#define ARM_CTRL_TIMEOUT_MS    80U   // 主手约 20ms 一帧

// 保留原有只读指针的布局，控制任务统一使用下方的整帧快照。
typedef __packed struct
{
    __packed struct
    {
        uint16_t joint1_ecd;
        uint16_t joint2_ecd;
        uint16_t joint3_ecd;
        uint16_t joint4_ecd;
        uint16_t JIAzhuan_state;
        uint16_t arm_reset;
    } joint_data;
} ARM_ctrl_t;

typedef struct
{
    int16_t  raw[4];    // 主手相对零点的有符号计数，4096 对应一圈
    uint16_t key;       // 主手按键状态，0 或 1
    uint8_t  seq;       // 帧头序号，255 后回到 0
    uint8_t  streak;    // 连续有效帧数，最大 255，离线时为 0
    uint32_t rx_ms;     // 最后一帧有效数据的 HAL 时刻
    uint32_t count;     // 接收总数，重复帧不计
    uint32_t epoch;     // 首帧、跳号、断流后恢复均递增，供任务识别中途断流
} arm_snapshot_t;

const ARM_ctrl_t *get_arm_control_point(void);
void arm_control_init(void);
void arm_frame_parse(volatile const uint8_t *buf, uint16_t len);
uint8_t arm_ctrl_is_online(void);

// 原子读取同一帧的全部信息，返回 1 表示未超时，连续帧门限由控制任务判断。
uint8_t arm_get_snapshot(arm_snapshot_t *out);

#endif
