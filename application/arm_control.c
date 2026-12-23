#include "arm_control.h"
#include "main.h"
#include "bsp_rc_arm.h"
#include "remote_control.h"
#include "bsp_usart.h"
#include "string.h"
#include "Calc_CRC.h"


extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;

/* 自定义控制器在线检测（心跳） */
volatile uint32_t g_arm_ctrl_last_ms = 0U;
volatile uint8_t  g_arm_ctrl_seen = 0U;

uint8_t arm_ctrl_is_online(void)
{
    if (!g_arm_ctrl_seen) return 0U;
    return ((uint32_t)(HAL_GetTick() - g_arm_ctrl_last_ms) < ARM_CTRL_TIMEOUT_MS) ? 1U : 0U;
}
 

ARM_ctrl_t arm_ctrl;
volatile uint32_t hand_load_sample;
volatile uint8_t vofa_mail[16], vofa_link;

// 双缓冲区接收（长度保持原有配置）
static uint8_t arm_rx_buf[2][ARM_RX_BUF_NUM];

static void arm_to_usart1(uint8_t *sbus);
static void arm_to_rc(volatile const uint8_t *arm_buf, ARM_ctrl_t *arm_ctrl);

void arm_control_init(void)
{
    // USART1 的 DMA 双缓冲已由 remote_control_init() 里的 RC_init() 配置完成（256字节缓冲）。
    // 这里不能再调 Arm_rc_init()，否则会重写 hdma_usart1_rx 的 M0AR/M1AR，
    // 把遥控器那一路的 DMA 接收抢走，两边都收不到数据。
    memset(&arm_ctrl, 0, sizeof(arm_ctrl));
}

// 获取控制数据指针
const ARM_ctrl_t *get_arm_control_point(void)
{
    return &arm_ctrl;
}

//// 串口1中断服务函数
//void USART1_IRQHandler(void)
//{
//	  //HAL_UART_IRQHandler(&huart1);

//    if(huart1.Instance->SR & UART_FLAG_RXNE) // 接收到单个字节
//    {
//        __HAL_UART_CLEAR_PEFLAG(&huart1); // 清除奇偶校验错误标志
//    }
//    else if(USART1->SR & UART_FLAG_IDLE) // 空闲帧中断
//    {
//        static uint16_t this_time_rx_len = 0;

//        __HAL_UART_CLEAR_PEFLAG(&huart1); // 清除标志

//        // 判断当前使用的DMA缓冲区（双缓冲切换）
//        if ((hdma_usart1_rx.Instance->CR & DMA_SxCR_CT) == RESET)
//        {
//            /* 当前使用缓冲区0 */
//            __HAL_DMA_DISABLE(&hdma_usart1_rx); // 失能DMA
//            // 计算接收长度 = 设定长度 - 剩余长度
//            this_time_rx_len = ARM_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;
//            hdma_usart1_rx.Instance->NDTR = ARM_RX_BUF_NUM; // 重置接收长度
//            hdma_usart1_rx.Instance->CR |= DMA_SxCR_CT; // 切换到缓冲区1
//            __HAL_DMA_ENABLE(&hdma_usart1_rx); // 使能DMA

//            // 帧长度校验通过则解析数据
//            if(this_time_rx_len == ARM_FRAME_TOTAL_LENGTH)
//            {
//                arm_to_rc(arm_rx_buf[0], &arm_ctrl);
//            }
//        }
//        else
//        {
//            /* 当前使用缓冲区1 */
//            __HAL_DMA_DISABLE(&hdma_usart1_rx); // 失能DMA
//            this_time_rx_len = ARM_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR; // 计算长度
//            hdma_usart1_rx.Instance->NDTR = ARM_RX_BUF_NUM; // 重置长度
//            hdma_usart1_rx.Instance->CR &= ~(DMA_SxCR_CT); // 切换到缓冲区0
//            __HAL_DMA_ENABLE(&hdma_usart1_rx); // 使能DMA

//            // 帧长度校验通过则解析数据
//            if(this_time_rx_len == ARM_FRAME_TOTAL_LENGTH)
//            {
//                arm_to_rc(arm_rx_buf[1], &arm_ctrl);
//              //arm_to_usart1(arm_rx_buf[1]);
//            }
//        }
//    }
//}

/**
  * @brief          通过USART1发送ARM数据
  * @param[in]      arm_data: ARM接收数据, 39字节
  * @retval         none
  */
static void arm_to_usart1(uint8_t *arm_data)
{
    static uint8_t usart_tx_buf[39]; 
    static uint8_t i = 0;

    usart_tx_buf[0] = 0xA5; 
    memcpy(usart_tx_buf + 1, arm_data, 38); 

    
    for(i = 0, usart_tx_buf[38] = 0; i < 38; i++)
    {
        usart_tx_buf[38] += usart_tx_buf[i];
    }

    usart1_tx_dma_enable(usart_tx_buf, 39); 
}

/**
  * @brief          ARM数据解析（保持原有校验和解析逻辑）
  * @param[in]      arm_buf: 接收缓冲区数据
  * @param[out]     arm_ctrl: 解析后控制数据
  * @retval         none
  */
static void arm_to_rc(volatile const uint8_t *arm_buf, ARM_ctrl_t *arm_ctrl)
{
    if (arm_buf == NULL || arm_ctrl == NULL)
    {
        return;
    }

   // 1. 帧头校验（0xA5）
    if (arm_buf[0] != 0xA5 || arm_buf[1] != ARM_FRAME_DATA_LEN || arm_buf[2] != 0U)
    {
        return;
    }

    // 2. 帧头CRC8校验（前5字节）
    uint8_t crc8_calc = Verify_CRC8_Check_Sum((uint8_t*)&arm_buf[0], 5);
    if (crc8_calc != 1)
    {
        return;
    }

    // 3. 命令码校验（0x0302，大端格式）
    uint16_t cmd_id = (arm_buf[6] << 8) | arm_buf[5];
    if (cmd_id != CONTROLLER_CMD_ID)
    {
        return;
    }

    // 4. 整包CRC16校验（0~38字节）
    uint8_t crc16_result = Verify_CRC16_Check_Sum((uint8_t*)&arm_buf[0], ARM_FRAME_TOTAL_LENGTH);
    if (crc16_result != 1)
    {
        return;
    }

    // 数据提取（保持原有逻辑）
    uint16_t rc_arm_data[8];
    rc_arm_data[0] = (arm_buf[7] << 8)  | arm_buf[8];
    rc_arm_data[1] = (arm_buf[9] << 8)  | arm_buf[10];
    rc_arm_data[2] = (arm_buf[11] << 8) | arm_buf[12];
    rc_arm_data[3] = (arm_buf[13] << 8) | arm_buf[14];
		rc_arm_data[4] = (arm_buf[15] << 8) | arm_buf[16];
    rc_arm_data[5] = (arm_buf[17] << 8) | arm_buf[18];
		
    arm_ctrl->joint_data.joint1_ecd = rc_arm_data[0];
		arm_ctrl->joint_data.joint2_ecd = rc_arm_data[1];
		arm_ctrl->joint_data.joint3_ecd = rc_arm_data[2];
		arm_ctrl->joint_data.joint4_ecd = rc_arm_data[3];
		arm_ctrl->joint_data.JIAzhuan_state=rc_arm_data[4];
		arm_ctrl->joint_data.arm_reset  =rc_arm_data[5];

        /* 在线心跳：每收到一帧合法 0x0302 帧就刷新，供上层判断控制器是否离线 */
        /* data[12..13]。旧版主手发送 00 00，无法触发负载。 */
        const uint32_t now = HAL_GetTick();
        uint32_t epoch = hand_load_sample & 0xFFFFFF00U;
        const uint8_t level = ((arm_buf[19] == 0xB0U || arm_buf[19] == 0xB1U) &&
                               (arm_buf[19] ^ arm_buf[20]) == 0xFFU) ? arm_buf[19] : 0U;
        if (!g_arm_ctrl_seen || now - g_arm_ctrl_last_ms >= ARM_CTRL_TIMEOUT_MS ||
            (level == 0U && (hand_load_sample & 0xFFU) != 0U))
            epoch += 256U;
        hand_load_sample = epoch | level;
        /* 仅在帧长、命令字和两级 CRC 均通过后提交。 */
        vofa_link = (arm_buf[21] == 0xB6U || arm_buf[21] == 0xB7U);
        if (arm_buf[21] == 0xB7U)
        {
            for (unsigned i=1; i<16; ++i) vofa_mail[i]=arm_buf[21+i];
            vofa_mail[0]=0xB7U;
        }
        g_arm_ctrl_last_ms = now;
        g_arm_ctrl_seen = 1U;
}

/**
  * @brief          自定义控制器帧解析入口（由 USART1 空闲中断调用）
  * @param[in]      buf: 接收到的原始帧
  * @param[in]      len: 帧长度
  * @retval         none
  */
void arm_frame_parse(volatile const uint8_t *buf, uint16_t len)
{
    if (buf == NULL) return;
    if (len != ARM_FRAME_TOTAL_LENGTH) return;

    // 帧头必须是 0xA5，命令码必须是 0x0302（与F1端一致）
    if (buf[0] != 0xA5) return;
    if ((((uint16_t)buf[6] << 8) | buf[5]) != CONTROLLER_CMD_ID) return;

    // 完整校验（CRC8帧头 + CRC16整包）在 arm_to_rc 内部完成
    arm_to_rc(buf, &arm_ctrl);
}

