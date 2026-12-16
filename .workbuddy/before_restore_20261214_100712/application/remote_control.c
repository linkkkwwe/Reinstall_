#include "remote_control.h"
#include "main.h"
#include "bsp_rc.h"
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "Calc_CRC.h"
#include "arm_control.h"
#include <stdint.h>


QueueHandle_t xJudgeFrameQueue = NULL;
extern TaskHandle_t xJudgeTaskHandle;

// IDLE 时若存在校验、帧、噪声、溢出错误，或仍有字节未被 DMA 取走，丢弃整帧。
#define RC_UART_RX_ERRORS  (UART_FLAG_PE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_ORE | UART_FLAG_RXNE)

// ------------------- 全局变量 -------------------
static RC_ctrl_t rc_ctrl;

/* 遥控器在线检测（心跳）：收到一帧合法遥控数据就刷新时间戳 */
volatile uint32_t g_rc_last_ms = 0U;
volatile uint8_t  g_rc_seen = 0U;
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

// 先解到局部结构，通过检查再统一发布，坏帧不能覆盖上一次有效数据。
static void rc_publish(const RC_ctrl_t *rc)
{
    uint8_t i;
    uint32_t primask;
    for (i = 0U; i < 4U; i++)
    {
        if (rc->rc.ch[i] < RC_CH_VALUE_MIN - RC_CH_VALUE_OFFSET ||
            rc->rc.ch[i] > RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET) return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    rc_ctrl = *rc;
    g_rc_last_ms = HAL_GetTick();
    g_rc_seen = 1U;
    __set_PRIMASK(primask);
}

static void sbus_to_rc(volatile const uint8_t *buf, RC_ctrl_t *rc)
{
    if (buf == NULL || rc == NULL) return;

    // 仅在串口切回 VT03 波特率时使用，沿用与主手相同的 CRC16。
    if (!Verify_CRC16_Check_Sum((uint8_t *)buf, RC_FRAME_LENGTH)) return;
    const remote_data_t *data = (const remote_data_t *)buf;
    if (data->mode_sw > 2U) return;

    // 摇杆通道值（去除中点偏移）
    rc->rc.ch[0] = (int16_t)data->ch_0 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[1] = (int16_t)data->ch_1 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[2] = (int16_t)data->ch_2 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[3] = (int16_t)data->ch_3 - RC_CH_VALUE_OFFSET;
    rc->rc.ch[4] = 0;   // 无第五通道

    // VT03 只保留原始 C/N/S 档，第二个拨杆无效
    rc->rc.s[0] = (char)data->mode_sw;
    rc->rc.s[1] = 0;

    // 按键
    rc->pause_btn = (uint8_t)data->pause;
    rc->custom_l  = (uint8_t)data->fn_1;
    rc->custom_r  = (uint8_t)data->fn_2;
    rc->trigger   = (uint8_t)data->trigger;
    rc->dial      = (int16_t)data->wheel - RC_CH_VALUE_OFFSET;

    // 鼠标
    rc->mouse.x = data->mouse_x;
    rc->mouse.y = data->mouse_y;
    rc->mouse.z = data->mouse_z;
    rc->mouse.press_l = data->mouse_left;
    rc->mouse.press_r = data->mouse_right;

    // 键盘
    rc->key.v = data->key;
    rc_publish(rc);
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

    // DBUS 没有 CRC，档位必须是 1/2/3，鼠标键只能是 0 或 1。
    if (rc->rc.s[0] == 0 || rc->rc.s[1] == 0 ||
        rc->mouse.press_l > 1U || rc->mouse.press_r > 1U) return;

    // 键盘
    rc->key.v = (uint16_t)(buf[14] | ((uint16_t)buf[15] << 8));

    // 第 5 通道可能是保留值，不作为有效帧的判断依据。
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
    rc_publish(rc);
}

void remote_control_init(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    g_rc_seen = 0U;
    g_rc_last_ms = 0U;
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

uint8_t rc_get_snapshot(RC_ctrl_t *out, uint32_t *rx_ms)
{
    uint8_t online;
    uint32_t primask;
    if (out == NULL) return 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    if ((uint32_t)(HAL_GetTick() - g_rc_last_ms) >= RC_TIMEOUT_MS)
    {
        g_rc_seen = 0U;
    }
    online = g_rc_seen;
    if (rx_ms != NULL) *rx_ms = g_rc_last_ms;
    if (online) *out = rc_ctrl;
    __set_PRIMASK(primask);

    if (!online) memset(out, 0, sizeof(*out));
    return online;
}

uint8_t rc_is_online(void)
{
    RC_ctrl_t snapshot;
    return rc_get_snapshot(&snapshot, NULL);
}

void USART1_IRQHandler(void)
{
    uint32_t status = huart1.Instance->SR;
    /* USART1 手动收 DMA，HAL 仍负责发送。发送结束若只处理 IDLE，
     * TCIE 会一直挂起，机械臂和 CAN 任务都可能得不到调度。 */
    if ((status & UART_FLAG_TC) && (huart1.Instance->CR1 & USART_CR1_TCIE))
        HAL_UART_IRQHandler(&huart1);
    if (status & UART_FLAG_IDLE)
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

        if (status & RC_UART_RX_ERRORS) return;

        // 主手独占 115200 的 USART1。短包、粘包同样交由定长入口拒绝，
        // 不允许疑似主手帧经裁判队列延迟重放。
        if (rx_len >= 7U && buf[0] == 0xA5U &&
            (((uint16_t)buf[6] << 8) | buf[5]) == CONTROLLER_CMD_ID)
        {
            if (huart1.Init.BaudRate == 115200U) arm_frame_parse(buf, rx_len);
        }
        else if (huart1.Init.BaudRate == 921600U && rx_len == RC_FRAME_LENGTH &&
                 buf[0] == 0xA9 && buf[1] == 0x53)
        {
            RC_ctrl_t next;
            sbus_to_rc(buf, &next);
        }
        // 其余裁判系统帧（最短为 5 字节帧头、2 字节命令码和 2 字节 CRC）
        else if (rx_len >= 9U && buf[0] == 0xA5)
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
}

// ------------------- DBUS(DR16/DT7) 接收中断（USART3） -------------------
void USART3_IRQHandler(void)
{
    uint32_t status = huart3.Instance->SR;
    if (status & UART_FLAG_IDLE)
    {
        uint16_t rx_len;
        uint8_t *buf;

        __HAL_UART_CLEAR_IDLEFLAG(&huart3);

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

        // USART3 只接收 DT7，拒绝串口错误和长度异常，切换 DMA 后再丢弃。
        if (!(status & RC_UART_RX_ERRORS) && rx_len == DBUS_FRAME_LENGTH)
        {
            RC_ctrl_t next;
            dbus_to_rc(buf, &next);
        }
    }
}
