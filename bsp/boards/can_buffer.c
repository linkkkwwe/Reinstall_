#include "can_buffer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "CAN_receive.h"
#include "DMMotor.h"
#include "feed_4310.h"
#include "wheel_bench.h"
#include "dm_motor_drv.h"
extern CAN_HandleTypeDef hcan2;
extern CAN_HandleTypeDef hcan1;
/* 全局缓冲区初始化 */
CAN_RingBuf_t can1_tx_buf = {0};
CAN_RingBuf_t can2_tx_buf = {0};
CAN_RingBuf_t can1_rx_buf = {0};
CAN_RingBuf_t can2_rx_buf = {0};

/* 电机变量声明 */
extern DMMotor_measure_t DMMotor_joint1,DMMotor_joint2,DMMotor_joint3,DMMotor_joint4,DMMotor_jiazhuan;
extern motor_measure_t motor_chassis[4];
const DMMotor_Params_t* get_motor_params(uint8_t motor_id);

//对队列初始化
void CAN_RingBuf_Init(CAN_RingBuf_t *buf) {
    if (buf == NULL) return;
    buf->head = 0;//队列头
    buf->tail = 0;//队列尾
    buf->count = 0;
    memset(buf->buf, 0, sizeof(buf->buf));
}
/* 判空、判满与修改索引放在同一临界区，恢复调用前的中断状态。 */
uint8_t CAN_RingBuf_Write(CAN_RingBuf_t *buf, const CAN_Frame_t *frame)
{
    uint32_t mask;
    if (buf == NULL || frame == NULL) return 1;
    mask = __get_PRIMASK();
    __disable_irq();
    if (buf->count >= CAN_TX_BUF_SIZE)
    {
        if (buf == &can1_tx_buf) ++arm_can_diag.tx_drop;
        __set_PRIMASK(mask);
        return 1;
    }
    buf->buf[buf->tail] = *frame;
    buf->tail = (buf->tail + 1U) % CAN_TX_BUF_SIZE;
    ++buf->count;
    __set_PRIMASK(mask);
    return 0;
}

static uint8_t can_ring_front(CAN_RingBuf_t *buf, CAN_Frame_t *frame, uint8_t remove)
{
    uint32_t mask;
    if (buf == NULL || frame == NULL) return 1;
    mask = __get_PRIMASK();
    __disable_irq();
    if (buf->count == 0U)
    {
        __set_PRIMASK(mask);
        return 1;
    }
    *frame = buf->buf[buf->head];
    if (remove)
    {
        buf->head = (buf->head + 1U) % CAN_TX_BUF_SIZE;
        --buf->count;
    }
    __set_PRIMASK(mask);
    return 0;
}

uint8_t CAN_RingBuf_Read(CAN_RingBuf_t *buf, CAN_Frame_t *frame)
{
    return can_ring_front(buf, frame, 1U);
}

void CAN_RingBuf_Clear(CAN_RingBuf_t *buf)
{
    uint32_t mask;
    if (buf == NULL) return;
    mask = __get_PRIMASK();
    __disable_irq();
    buf->head = 0;
    buf->tail = 0;
    buf->count = 0;
    __set_PRIMASK(mask);
}

//把数据从队列发送
uint8_t CAN_Send_Enqueue(CAN_HandleTypeDef *hcan, uint32_t std_id, const uint8_t *data, uint8_t len) {
    if (hcan == NULL || data == NULL || len > 8) return 1;

    CAN_Frame_t frame = {0};
    frame.std_id = std_id;
    frame.len = len;
    memcpy(frame.data, data, len);

    /* 根据CAN句柄选择发送缓冲区 */
    if (hcan == &hcan1) {
        return CAN_RingBuf_Write(&can1_tx_buf, &frame);
    } else if (hcan == &hcan2) {
        return CAN_RingBuf_Write(&can2_tx_buf, &frame);
    }
    return 1;
}

//发送队列
uint8_t CAN_TxBuf_Process(CAN_HandleTypeDef *hcan, CAN_RingBuf_t *tx_buf) {
    if (hcan == NULL || tx_buf == NULL) return 0;

    uint8_t send_cnt = 0;
    CAN_Frame_t frame;
    uint32_t tx_mailbox;
    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;

    /* CAN 任务是唯一消费者。先看队首，HAL 接收后才出队。
       邮箱满时不再先取出再回退 head，防止生产者刚好覆盖这个槽。 */
    while (can_ring_front(tx_buf, &frame, 0U) == 0U) {
        const uint8_t is_joint3 = hcan == &hcan1 &&
            frame.std_id == CAN_joint3_MOTOR_ID + MIT_MODE;
        const uint8_t is_grip = hcan == &hcan1 &&
            frame.std_id == CAN_jiazhua_MOTOR_ID + MIT_MODE;
        /* 与 DMM_mit_ctrl(ID, 0, 0, 0, 0, 0) 的 MIT 编码一致。
           无力档丢弃旧的夹持和使能帧，允许零输出通过。读反馈请求使用独立 ID。 */
        static const uint8_t neutral_cmd[8] = {0x7F,0xFF,0x7F,0xF0,0x00,0x00,0x07,0xFF};
        if (is_grip && arm_behaviour == ARM_ZERO_FORCE &&
            (frame.len != 8U || memcmp(frame.data, neutral_cmd, 8U) != 0))
        {
            CAN_RingBuf_Read(tx_buf, &frame);
            continue;
        }
        if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U) break;
        tx_header.StdId = frame.std_id;
        tx_header.DLC = frame.len;
        if (HAL_CAN_AddTxMessage(hcan, &tx_header, frame.data, &tx_mailbox) != HAL_OK)
        {
            if (hcan == &hcan1) ++arm_can_diag.tx_error;
            break;
        }
        if (is_joint3) DMM_J3_RecordMailbox(frame.data);
        if (is_grip) ++arm_can_diag.grip.mailbox_count;
        if (hcan == &hcan1 && frame.std_id == 0x7FFU && frame.len == 4U &&
            frame.data[1] == 0U && frame.data[2] == 0xCCU && frame.data[3] == 0U)
        {
            if (frame.data[0] == CAN_joint4_MOTOR_ID) ++arm_can_diag.j4.poll_mailbox;
            if (frame.data[0] == CAN_jiazhua_MOTOR_ID) ++arm_can_diag.grip.poll_mailbox;
        }
        if (hcan == &hcan1 && frame.std_id == CAN_joint4_MOTOR_ID + MIT_MODE)
            ++arm_can_diag.j4.mailbox_count;
        CAN_RingBuf_Read(tx_buf, &frame);
        ++send_cnt;
    }
    return send_cnt;
}

/************************** 接收缓冲区数据解析（任务中处理） **************************/
/* J4、夹爪同时核对反馈 ID 和反馈首字节的电机号。
   算完一整帧再更新，避免高优先级 arm_task 读到新状态和旧位置。 */
static void can_decode_end_motor(const CAN_Frame_t *frame, uint8_t id,
                                 DMMotor_measure_t *motor, volatile arm_dm_diag_t *diag)
{
    DMMotor_measure_t sample;
    const DMMotor_Params_t *p = get_motor_params(id);
    uint32_t mask;
    if (p == NULL || frame->len != 8U || (frame->data[0] & 0x0FU) != id)
    {
        ++diag->bad_count;
        return;
    }
    get_DMMotor_measure(&sample, frame->data);
    sample.pos = uint_to_float(sample.pos_int, p->P_MIN, p->P_MAX, 16);
    sample.vel = uint_to_float(sample.vel_int, p->V_MIN, p->V_MAX, 12);
    sample.tor = uint_to_float(sample.tor_int, p->T_MIN, p->T_MAX, 12);
    mask = __get_PRIMASK();
    __disable_irq();
    *motor = sample;
    diag->last_feedback_ms = HAL_GetTick();
    diag->status = sample.err;
    ++diag->feedback_count;
    __set_PRIMASK(mask);
}

static uint32_t arm_j2_feedback_ms;
static uint32_t arm_j3_feedback_ms;

uint32_t CAN_GetArmGravityFeedbackTime(uint16_t motor_id)
{
    return motor_id == CAN_joint2_MOTOR_ID ? arm_j2_feedback_ms : arm_j3_feedback_ms;
}
uint8_t CAN_RxBuf_Process(void) {
    uint8_t process_cnt = 0;
    CAN_Frame_t frame;
    const DMMotor_Params_t* params;

    /* 处理CAN1接收缓冲区 */
    while (CAN_RingBuf_Read(&can1_rx_buf, &frame) == 0) {
        /* CAN1 两个 3508 先分流，避免编码器高字节被当成达妙的电机编号。 */
        if (frame.std_id == CAN_3508_M1_ID || frame.std_id == CAN_3508_M2_ID) {
            wheel_receive(frame.std_id, frame.data, frame.len, frame.rx_time_ms);
            ++process_cnt;
            continue;
        }
        process_cnt++;
        /* 解析CAN1接收的数据（达妙电机/底盘电机） */
        if (frame.len == 8U)
        {
            const uint8_t id = frame.data[0] & 0x0FU;
            if (id == CAN_joint4_MOTOR_ID && frame.std_id != CAN_joint4_REC_ID)
            {
                arm_can_diag.j4.other_id = (uint16_t)frame.std_id;
                ++arm_can_diag.j4.other_count;
            }
            if (id == CAN_jiazhua_MOTOR_ID && frame.std_id != CAN_jiazhuan_REC_ID)
            {
                arm_can_diag.grip.other_id = (uint16_t)frame.std_id;
                ++arm_can_diag.grip.other_count;
            }
        }
        /* Publish decoded positions and their RX timestamps together. */
        taskENTER_CRITICAL();
        switch (frame.std_id) {
            case CAN_joint1_REC_ID:
                get_DMMotor_measure(&DMMotor_joint1, frame.data);
                params = get_motor_params(DM4310_ID);
                if (params) {
                    DMMotor_joint1.pos = uint_to_float(DMMotor_joint1.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint1.vel = uint_to_float(DMMotor_joint1.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint1.tor = uint_to_float(DMMotor_joint1.tor_int, params->T_MIN, params->T_MAX, 12);
                }
                break;
            case CAN_joint2_REC_ID:
                if (frame.len != 8U || (frame.data[0] & 0x0FU) != CAN_joint2_MOTOR_ID)
                {
                    break;
                }
                get_DMMotor_measure(&DMMotor_joint2, frame.data);
                params = get_motor_params(DM10010_ID);
                if (params) {
                    DMMotor_joint2.pos = uint_to_float(DMMotor_joint2.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint2.vel = uint_to_float(DMMotor_joint2.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint2.tor = uint_to_float(DMMotor_joint2.tor_int, params->T_MIN, params->T_MAX, 12);
                    arm_j2_feedback_ms = frame.rx_time_ms;
                }
                break;
            case CAN_joint3_REC_ID:
                if (frame.len != 8U || (frame.data[0] & 0x0FU) != CAN_joint3_MOTOR_ID)
                {
                    break;
                }
                get_DMMotor_measure(&DMMotor_joint3, frame.data);
                params = get_motor_params(DM8009_ID);
                if (params) {
                    DMMotor_joint3.pos = uint_to_float(DMMotor_joint3.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint3.vel = uint_to_float(DMMotor_joint3.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint3.tor = uint_to_float(DMMotor_joint3.tor_int, params->T_MIN, params->T_MAX, 12);
                    /* 位置解析完成后才把这帧标为可用于闭环。 */
                    DMM_J3_RecordFeedback(DMMotor_joint3.err);
                    arm_j3_feedback_ms = frame.rx_time_ms;
                }
							
                break;
            case CAN_joint4_REC_ID:
                can_decode_end_motor(&frame, CAN_joint4_MOTOR_ID, &DMMotor_joint4, &arm_can_diag.j4);
                break;
            case CAN_jiazhuan_REC_ID:
                can_decode_end_motor(&frame, CAN_jiazhua_MOTOR_ID, &DMMotor_jiazhuan, &arm_can_diag.grip);
                break;
            default: break;
        }
        taskEXIT_CRITICAL();
    }

    /* 处理CAN2接收缓冲区（底盘3508电机） */
    while (CAN_RingBuf_Read(&can2_rx_buf, &frame) == 0) {
        process_cnt++;
        switch (frame.std_id) {
            case FEED_RX:
                feed_receive(frame.data, frame.len, frame.rx_time_ms);
                break;
            case CAN_3508_M1_ID:
            case CAN_3508_M2_ID:
            case CAN_3508_M3_ID:
            case CAN_3508_M4_ID: {
                uint8_t i = frame.std_id - CAN_3508_M1_ID;
                get_motor_measure(&motor_chassis[i], frame.data);
                break;
            }
				   
            default: break;
        }
    }
    return process_cnt;
}

