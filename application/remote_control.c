#include "remote_control.h"
#include "main.h"
#include "bsp_rc.h"
#include <string.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "refree_judge.h"
#include "arm_control.h"
#include <stdint.h>


QueueHandle_t xJudgeFrameQueue = NULL;
extern TaskHandle_t xJudgeTaskHandle;




// ------------------- 全局变量 -------------------
static RC_ctrl_t rc_ctrl;
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];   // DMA双缓冲
static uint8_t dbus_rx_buf[2][DBUS_RX_BUF_NUM];   // DBUS(DR16) DMA双缓冲

// 以下外部中断相关的句柄，由HAL库提供
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;
// ------------------- 官方21字节协议结构体 -------------------
typedef __packed struct
{
    uint8_t  sof_1;          // 固定 0xA9
    uint8_t  sof_2;          // 固定 0x53
    uint64_t ch_0:11;
    uint64_t ch_1:11;
    uint64_t ch_2:11;
    uint64_t ch_3:11;
    uint64_t mode_sw:2;
    uint64_t pause:1;//接收端暂停键
    uint64_t fn_1:1;//自定义左键
    uint64_t fn_2:1;//自定义右键
    uint64_t wheel:11;
    uint64_t trigger:1;
    int16_t  mouse_x;
    int16_t  mouse_y;
    int16_t  mouse_z;
    uint8_t  mouse_left:2;
    uint8_t  mouse_right:2;
    uint8_t  mouse_middle:2;
    uint8_t  reserved_mouse:2;   // 低位补齐到16位
    uint16_t key;
    uint16_t crc16;
} remote_data_t;

// ------------------- CRC16 校验函数 -------------------
static uint16_t crc16_init = 0xFFFF;
static const uint16_t crc16_tab[256] = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
    0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
    0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
    0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
    0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
    0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
    0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
    0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
    0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
    0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
    0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
    0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
    0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
    0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
    0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
    0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
    0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
    0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
    0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
    0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
    0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
    0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
    0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
    0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
    0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
    0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
    0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
    0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
    0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
    0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
    0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
    0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
};

static uint16_t get_crc16_check_sum(uint8_t *p_msg, uint16_t len, uint16_t crc16)
{
    uint8_t data;
    if (p_msg == NULL) return 0xFFFF;
    while (len--) {
        data = *p_msg++;
        crc16 = (crc16 >> 8) ^ crc16_tab[(crc16 ^ data) & 0x00FF];
    }
    return crc16;
}

static bool verify_crc16_check_sum(uint8_t *p_msg, uint16_t len)
{
    if (p_msg == NULL || len <= 2) return false;
    uint16_t calc = get_crc16_check_sum(p_msg, len - 2, crc16_init);
    // 小端模式：低字节在前，高字节在后
    return ((calc & 0xFF) == p_msg[len - 2]) && ((calc >> 8) == p_msg[len - 1]);
}



static void sbus_to_rc(volatile const uint8_t *buf, RC_ctrl_t *rc)
{
    if (buf == NULL || rc == NULL) return;

    // CRC校验不通过则丢弃该帧
    if (!verify_crc16_check_sum((uint8_t*)buf, RC_FRAME_LENGTH)) return;

    remote_data_t *data = (remote_data_t*)buf;

    // 摇杆通道值（去除中点偏移）
    rc->rc.ch[0] = (int16_t)data->ch_0 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[1] = (int16_t)data->ch_1 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[2] = (int16_t)data->ch_2 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[3] = (int16_t)data->ch_3 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[4] = 0;   // 无第五通道

    // 拨杆开关（mode_sw有效），映射为1/2/3
    rc->rc.s[0] = data->mode_sw;
    rc->rc.s[1] = 0;

    // 按键
    rc->pause_btn = data->pause;
    rc->custom_l  = data->fn_1;
    rc->custom_r  = data->fn_2;
    rc->trigger   = data->trigger;
    rc->dial      = (int16_t)data->wheel - RC_CH_VALUE_OFFSET;

    // 鼠标
    rc->mouse.x = data->mouse_x;
    rc->mouse.y = data->mouse_y;
    rc->mouse.z = data->mouse_z;
    rc->mouse.press_l = data->mouse_left;
    rc->mouse.press_r = data->mouse_right;

    // 键盘
    rc->key.v = data->key;
}

// ------------------- DBUS(DR16/DT7) 18字节解析 -------------------
static void dbus_to_rc(volatile const uint8_t *buf, RC_ctrl_t *rc)
{
    if (buf == NULL || rc == NULL) return;

    // 通道0~3：各11位，位打包
    rc->rc.ch[0] = ((int16_t)buf[0] | ((int16_t)buf[1] << 8)) & 0x07FF;
    rc->rc.ch[1] = (((int16_t)buf[1] >> 3) | ((int16_t)buf[2] << 5)) & 0x07FF;
    rc->rc.ch[2] = (((int16_t)buf[2] >> 6) | ((int16_t)buf[3] << 2) | ((int16_t)buf[4] << 10)) & 0x07FF;
    rc->rc.ch[3] = (((int16_t)buf[4] >> 1) | ((int16_t)buf[5] << 7)) & 0x07FF;

    // 拨杆：字节5的 bit6-7 = 左(s[0])、bit4-5 = 右(s[1])（实机核对，与手册附录相反）
    rc->rc.s[0] = ((buf[5] >> 6) & 0x0003);
    rc->rc.s[1] = ((buf[5] >> 4) & 0x0003);

    // 鼠标
    rc->mouse.x = (int16_t)(buf[6] | ((int16_t)buf[7] << 8));
    rc->mouse.y = (int16_t)(buf[8] | ((int16_t)buf[9] << 8));
    rc->mouse.z = (int16_t)(buf[10] | ((int16_t)buf[11] << 8));
    rc->mouse.press_l = buf[12];
    rc->mouse.press_r = buf[13];

    // 键盘
    rc->key.v = (uint16_t)(buf[14] | ((uint16_t)buf[15] << 8));

    // 第5通道（DR16 保留字节，一般无意义）
    rc->rc.ch[4] = (int16_t)(buf[16] | ((int16_t)buf[17] << 8));

    // 去掉中值偏移
    rc->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc->rc.ch[4] -= RC_CH_VALUE_OFFSET;

    // VT03 专属字段，DBUS 下没有，清零
    rc->dial      = 0;
    rc->custom_l  = 0;
    rc->custom_r  = 0;
    rc->trigger   = 0;
    rc->pause_btn = 0;
}

void remote_control_init(void)
{
    // 设置底层初始化函数（开启DMA双缓冲并启动接收）
    RC_init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
    // DBUS(DR16/DT7) 走 USART3，与上面那路并存
    RC_init_dbus(dbus_rx_buf[0], dbus_rx_buf[1], DBUS_RX_BUF_NUM);
    // 创建队列，用于接收裁判系统帧（可缓存5帧）
    xJudgeFrameQueue = xQueueCreate(5, sizeof(judge_frame_msg_t));
}

const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}
void USART1_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);

        uint16_t rx_len;
        uint8_t *buf;

        // 判断当前DMA使用的缓冲区
        if ((hdma_usart1_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            rx_len = SBUS_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;
            hdma_usart1_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            hdma_usart1_rx.Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart1_rx);
            buf = sbus_rx_buf[0];
        }
        else
        {
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            rx_len = SBUS_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;
            hdma_usart1_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            hdma_usart1_rx.Instance->CR &= ~DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart1_rx);
            buf = sbus_rx_buf[1];
        }

        // 1. 自定义控制器帧（39字节，帧头0xA5 + cmd_id 0x0302）
        //    必须排在裁判系统分支之前：两者同为 0xA5 开头，
        //    若先命中下面的 rx_len>=5 分支，整包会被塞进裁判队列，控制器数据就丢了。
        if (rx_len == ARM_FRAME_TOTAL_LENGTH && buf[0] == 0xA5 &&
            ((((uint16_t)buf[6]) << 8) | buf[5]) == CONTROLLER_CMD_ID)
        {
            arm_frame_parse(buf, rx_len);
        }
        // 2. 遥控器帧（21字节，帧头0xA9 0x53）
        else if (rx_len == RC_FRAME_LENGTH && buf[0] == 0xA9 && buf[1] == 0x53)
        {
            sbus_to_rc(buf, &rc_ctrl);
        }
        // 3. 裁判系统帧（帧头0xA5）
        else if (rx_len >= 5 && buf[0] == 0xA5)
        {
            judge_frame_msg_t msg;
            msg.len = (rx_len > JUDGE_MAX_FRAME_LEN) ? JUDGE_MAX_FRAME_LEN : rx_len;//帧长没有超过最大长度
            memcpy(msg.data, buf, msg.len);

            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            if (xJudgeFrameQueue != NULL)
            {
                xQueueSendFromISR(xJudgeFrameQueue, &msg, &xHigherPriorityTaskWoken);
                if (xJudgeTaskHandle != NULL)
                {
                    vTaskNotifyGiveFromISR(xJudgeTaskHandle, &xHigherPriorityTaskWoken);
                }
            }
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
   
    }
    /* RX uses IDLE + double-buffer DMA. Only complete the HAL TX transfer here. */
    if ((USART1->CR1 & USART_CR1_TCIE) && (USART1->SR & USART_SR_TC))
    {
        __HAL_UART_DISABLE_IT(&huart1, UART_IT_TC);
        huart1.gState = HAL_UART_STATE_READY;
        HAL_UART_TxCpltCallback(&huart1);
    }
}

// ------------------- DBUS(DR16/DT7) 接收中断（USART3） -------------------
void USART3_IRQHandler(void)
{
    // 偶校验下会置 PE/FE/NE/ORE 标志，必须清掉否则串口卡死
    if (huart3.Instance->SR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
    }
    else if (huart3.Instance->SR & UART_FLAG_IDLE)
    {
        uint16_t rx_len;
        uint8_t *buf;

        __HAL_UART_CLEAR_PEFLAG(&huart3);

        // 判断当前DMA正在写的那个缓冲区
        if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            rx_len = DBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = DBUS_RX_BUF_NUM;
            hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart3_rx);
            buf = dbus_rx_buf[0];
        }
        else
        {
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            rx_len = DBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = DBUS_RX_BUF_NUM;
            hdma_usart3_rx.Instance->CR &= ~DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart3_rx);
            buf = dbus_rx_buf[1];
        }

        // DBUS 无帧头无 CRC，只能靠定长 18 字节判定
        if (rx_len == DBUS_FRAME_LENGTH)
        {
            dbus_to_rc(buf, &rc_ctrl);
        }
    }
}
