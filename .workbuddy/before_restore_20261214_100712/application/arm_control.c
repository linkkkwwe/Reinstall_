#include "arm_control.h"
#include "main.h"
#include "string.h"
#include "Calc_CRC.h"

// USART1 是唯一写入端。旧指针只作兼容，不能用它分次取关节和按键。
static ARM_ctrl_t arm_ctrl;
static volatile arm_snapshot_t arm_rx;
static uint8_t arm_seen;

// 便于在 Watch 识别发送端格式变化，不参与在线判定。
volatile uint32_t g_arm_format_errors;

void arm_control_init(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // USART1 的 DMA 双缓冲由 remote_control_init() 配置，不能重复初始化。
    memset(&arm_ctrl, 0, sizeof(arm_ctrl));
    memset((void *)&arm_rx, 0, sizeof(arm_rx));
    arm_seen = 0U;
    g_arm_format_errors = 0U;
    __set_PRIMASK(primask);
}

const ARM_ctrl_t *get_arm_control_point(void)
{
    return &arm_ctrl;
}

uint8_t arm_get_snapshot(arm_snapshot_t *out)
{
    uint32_t primask;
    if (out == NULL) return 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    if ((uint32_t)(HAL_GetTick() - arm_rx.rx_ms) >= ARM_CTRL_TIMEOUT_MS)
    {
        arm_rx.streak = 0U;
    }
    *out = arm_rx;
    __set_PRIMASK(primask);
    return (out->streak != 0U) ? 1U : 0U;
}

uint8_t arm_ctrl_is_online(void)
{
    arm_snapshot_t snapshot;
    return arm_get_snapshot(&snapshot);
}

/**
  * @brief USART1 空闲中断仅将完整主手帧交至此处。
  *        帧头长度和命令码为小端，关节和按键为大端。
  */
void arm_frame_parse(volatile const uint8_t *buf, uint16_t len)
{
    uint8_t frame[ARM_FRAME_TOTAL_LENGTH];
    uint8_t i;
    uint32_t now;
    uint32_t primask;

    if (buf == NULL || len != ARM_FRAME_TOTAL_LENGTH) return;
    for (i = 0U; i < ARM_FRAME_TOTAL_LENGTH; i++) frame[i] = buf[i];

    if (frame[0] != 0xA5U ||
        (frame[1] | ((uint16_t)frame[2] << 8)) != ARM_FRAME_DATA_LEN ||
        (frame[5] | ((uint16_t)frame[6] << 8)) != CONTROLLER_CMD_ID ||
        !Verify_CRC8_Check_Sum(frame, ARM_FRAME_HEADER_LEN) ||
        !Verify_CRC16_Check_Sum(frame, ARM_FRAME_TOTAL_LENGTH))
    {
        return;
    }

    // F1 的 Key_GetMode() 只有 0/1，后面 20 个保留字节全部填零。
    if (frame[15] != 0U || frame[16] > 1U)
    {
        g_arm_format_errors++;
        return;
    }
    for (i = 17U; i < ARM_FRAME_TOTAL_LENGTH - ARM_FRAME_CRC16_LEN; i++)
    {
        if (frame[i] != 0U)
        {
            g_arm_format_errors++;
            return;
        }
    }

    // 即使已经离线，持续重放同一帧也不能恢复心跳。
    if (arm_seen && frame[3] == arm_rx.seq) return;

    now = HAL_GetTick();
    primask = __get_PRIMASK();
    __disable_irq();
    if (arm_rx.streak == 0U || (uint32_t)(now - arm_rx.rx_ms) >= ARM_CTRL_TIMEOUT_MS ||
        (uint8_t)(frame[3] - arm_rx.seq) != 1U)
    {
        // 首次接收、重启、丢帧或超时，重新累计连续帧。
        arm_rx.streak = 1U;
        arm_rx.epoch++;
    }
    else if (arm_rx.streak < 255U)
    {
        arm_rx.streak++;
    }
    for (i = 0U; i < 4U; i++)
    {
        arm_rx.raw[i] = (int16_t)(((uint16_t)frame[7 + 2 * i] << 8) | frame[8 + 2 * i]);
    }
    arm_rx.key = frame[16];
    arm_rx.seq = frame[3];
    arm_rx.rx_ms = now;
    arm_rx.count++;
    arm_seen = 1U;

    arm_ctrl.joint_data.joint1_ecd = (uint16_t)arm_rx.raw[0];
    arm_ctrl.joint_data.joint2_ecd = (uint16_t)arm_rx.raw[1];
    arm_ctrl.joint_data.joint3_ecd = (uint16_t)arm_rx.raw[2];
    arm_ctrl.joint_data.joint4_ecd = (uint16_t)arm_rx.raw[3];
    arm_ctrl.joint_data.JIAzhuan_state = arm_rx.key;
    // arm_reset 在当前协议中属于保留字节，保持初始化值 0。
    __set_PRIMASK(primask);
}
