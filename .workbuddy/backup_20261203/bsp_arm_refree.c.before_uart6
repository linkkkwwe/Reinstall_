#include "bsp_arm_refree.h"
#include "main.h"
#include "arm_control.h"
#include "string.h"
#include "judge_task.h"
extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern ARM_ctrl_t arm_ctrl;  // 全局ARM控制变量
uint16_t jbus_rx_len = 0;  // 接收数据长度
// 裁判系统接收缓冲区（双缓冲）
static uint8_t judge_rx_buf[2][JUDGE_RX_BUF_SIZE];

// 裁判系统DMA双缓冲区初始化（模仿arm_control.c的风格）
void Judge_rc_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    // 使能串口6接收的DMA传输
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);

    // 使能串口6空闲中断
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);

    // 临时失能串口6的DMA
    __HAL_DMA_DISABLE(&hdma_usart6_rx);

    // 确保DMA完全关闭
    while(hdma_usart6_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_rx);
    } 

    // 配置DMA的外设地址（指向USART6的数据寄存器DR）
    hdma_usart6_rx.Instance->PAR = (uint32_t) & (USART6->DR);

    // 配置第一个内存缓冲区地址
    hdma_usart6_rx.Instance->M0AR = (uint32_t)(rx1_buf);

    // 配置第二个内存缓冲区地址
    hdma_usart6_rx.Instance->M1AR = (uint32_t)(rx2_buf);

    // 配置每个缓冲区的最大数据长度
    hdma_usart6_rx.Instance->NDTR = dma_buf_num;

    // 使能DMA双缓冲区模式
    SET_BIT(hdma_usart6_rx.Instance->CR, DMA_SxCR_DBM);

    // 使能DMA
    __HAL_DMA_ENABLE(&hdma_usart6_rx);
}

// 初始化裁判系统DMA接收
void Judge_Init_DMA(void)
{
    Judge_rc_init(judge_rx_buf[0], judge_rx_buf[1], JUDGE_RX_BUF_SIZE);
}





void USART6_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart6, UART_FLAG_RXNE))
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);
    }
    else if (__HAL_UART_GET_FLAG(&huart6, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart6);

        uint16_t this_time_rx_len = 0;
        uint8_t *src_buf = NULL;

        // 判断当前使用的DMA缓冲区
        if ((hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            // 缓冲区0
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            this_time_rx_len = JUDGE_RX_BUF_SIZE - hdma_usart6_rx.Instance->NDTR;
            hdma_usart6_rx.Instance->NDTR = JUDGE_RX_BUF_SIZE;
            hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart6_rx);
            src_buf = judge_rx_buf[0];
        }
        else
        {
            // 缓冲区1
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            this_time_rx_len = JUDGE_RX_BUF_SIZE - hdma_usart6_rx.Instance->NDTR;
            hdma_usart6_rx.Instance->NDTR = JUDGE_RX_BUF_SIZE;
            hdma_usart6_rx.Instance->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(&hdma_usart6_rx);
            src_buf = judge_rx_buf[1];
        }
				if (jbus_rx_len + this_time_rx_len <= 200)
				{
						memcpy(jbus_rx_buffer + jbus_rx_len, src_buf, this_time_rx_len);
						jbus_rx_len += this_time_rx_len;
				}
    }
}

/**
  * @brief          从裁判系统数据中提取ARM控制数据
  * @param[in]      robot_data: 裁判系统自定义机器人数据指针
  * @retval         none
  */
void extract_arm_control_data(ext_custom_robot_data_t* robot_data)
{
    if (robot_data == NULL)
    {
        return;
    }
    uint8_t* data = robot_data->data;  // 30字节数据
    
    // 解析6个16位数据（前12字节）
    uint16_t rc_arm_data[6];
    rc_arm_data[0] = (data[0] << 8)  | data[1];   // 关节1
    rc_arm_data[1] = (data[2] << 8)  | data[3];   // 关节2
    rc_arm_data[2] = (data[4] << 8)  | data[5];   // 关节3
    rc_arm_data[3] = (data[6] << 8)  | data[7];   // 关节4
    rc_arm_data[4] = (data[8] << 8)  | data[9];   // 夹转状态
    rc_arm_data[5] = (data[10] << 8) | data[11];  // 复位状态
    
//    // 保存到全局ARM控制结构体
//    arm_ctrl.judge_joint_data.joint1_ecd = rc_arm_data[0];
//    arm_ctrl.judge_joint_data.joint2_ecd = rc_arm_data[1];
//    arm_ctrl.judge_joint_data.joint3_ecd = rc_arm_data[2];
//    arm_ctrl.judge_joint_data.joint4_ecd = rc_arm_data[3];
//    arm_ctrl.judge_joint_data.JIAzhuan_state = rc_arm_data[4];
//    arm_ctrl.judge_joint_data.arm_reset = rc_arm_data[5];
//    
	}


	
	