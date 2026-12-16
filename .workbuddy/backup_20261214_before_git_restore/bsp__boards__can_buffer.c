#include "cmsis_os.h"
#include "can_buffer.h"
#include "CAN_receive.h"
#include "DMMotor.h"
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
//写入队列
uint8_t CAN_RingBuf_Write(CAN_RingBuf_t *buf, const CAN_Frame_t *frame) {
    if (buf == NULL || frame == NULL) return 1;
    if (buf->count >= CAN_TX_BUF_SIZE) return 1;  // 队列满

    /* 关中断保护，避免中断/任务同时写 */
    __disable_irq();
    buf->buf[buf->tail] = *frame;//将队列写入值
    buf->tail = (buf->tail + 1) % CAN_TX_BUF_SIZE;
    buf->count++;
    __enable_irq();
    return 0;
}
//读队列
uint8_t CAN_RingBuf_Read(CAN_RingBuf_t *buf, CAN_Frame_t *frame) {
    if (buf == NULL || frame == NULL) return 1;
    if (buf->count == 0) return 1;  // 队列空

    /* 关中断保护，避免中断/任务同时读 */
    __disable_irq();
    *frame = buf->buf[buf->head];//读取队列的值
    buf->head = (buf->head + 1) % CAN_TX_BUF_SIZE;
    buf->count--;
    __enable_irq();
    return 0;
}
//清除缓存区的值
void CAN_RingBuf_Clear(CAN_RingBuf_t *buf) {
    if (buf == NULL) return;
    __disable_irq();//将头部尾部和数据清空
    buf->head = 0;
    buf->tail = 0;
    buf->count = 0;
    __enable_irq();
}

//把数据从队列发送
uint8_t CAN_Send_Enqueue(CAN_HandleTypeDef *hcan, uint32_t std_id, const uint8_t *data, uint8_t len) {
    if (hcan == NULL || data == NULL || len > 8) return 1;

    CAN_Frame_t frame = {0};
    frame.arrival_ms = HAL_GetTick();
    frame.hcan = hcan;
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

    // 循环发送：直到缓冲区空 或 邮箱满
    while (CAN_RingBuf_Read(tx_buf, &frame) == 0) {
        const uint8_t is_joint3 = hcan == &hcan1 &&
            frame.std_id == CAN_joint3_MOTOR_ID + MIT_MODE;
        /* 超时的使能和位置帧不能在总线恢复后补发。失能帧保留。 */
        if (hcan == &hcan1 && frame.std_id >= 2U && frame.std_id <= 4U &&
            HAL_GetTick() - frame.arrival_ms > 10U &&
            !(frame.len == 8U && frame.data[7] == 0xFDU &&
              memcmp(frame.data, "\xff\xff\xff\xff\xff\xff\xff", 7U) == 0))
            continue;
        if (is_joint3 && !DMM_J3_AllowTx(frame.data, frame.len))
        {
            continue;
        }

        tx_header.StdId = frame.std_id;
        tx_header.DLC = frame.len;

        // 若邮箱满，直接重新入队并退出（避免死等）
        if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0) {
            __disable_irq();
            tx_buf->head = (tx_buf->head - 1 + CAN_TX_BUF_SIZE) % CAN_TX_BUF_SIZE;
            tx_buf->count++;
            __enable_irq();
            break; // 邮箱满，下次再发
        }

        // 尝试发送，失败则重新入队并继续循环
        if (HAL_CAN_AddTxMessage(hcan, &tx_header, frame.data, &tx_mailbox) == HAL_OK) {
            if (is_joint3)
            {
                DMM_J3_RecordMailbox(frame.data);
            }
            send_cnt++;
        } else {
            __disable_irq();
            tx_buf->head = (tx_buf->head - 1 + CAN_TX_BUF_SIZE) % CAN_TX_BUF_SIZE;
            tx_buf->count++;
            __enable_irq();
            break; // 稍后重试队首，避免 HAL 连续返回错误时卡在本轮
        }
    }
    return send_cnt;
}

/************************** 接收缓冲区数据解析（任务中处理） **************************/
uint8_t CAN_RxBuf_Process(void) {
    uint8_t process_cnt = 0;
    CAN_Frame_t frame;
    const DMMotor_Params_t* params;

    /* 处理CAN1接收缓冲区 */
    while (CAN_RingBuf_Read(&can1_rx_buf, &frame) == 0) {
        process_cnt++;
        /* 解析CAN1接收的数据（达妙电机/底盘电机） */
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
                    break;
                vTaskSuspendAll();
                get_DMMotor_measure(&DMMotor_joint2, frame.data);
                params = get_motor_params(DM10010_ID);
                if (params) {
                    DMMotor_joint2.pos = uint_to_float(DMMotor_joint2.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint2.vel = uint_to_float(DMMotor_joint2.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint2.tor = uint_to_float(DMMotor_joint2.tor_int, params->T_MIN, params->T_MAX, 12);
                    DMMotor_joint2.rx_ms = frame.arrival_ms;
                }
                xTaskResumeAll();
                break;
            case CAN_joint3_REC_ID:
                if (frame.len != 8U || (frame.data[0] & 0x0FU) != CAN_joint3_MOTOR_ID)
                    break;
                vTaskSuspendAll();
                get_DMMotor_measure(&DMMotor_joint3, frame.data);
                params = get_motor_params(DM8009_ID);
                if (params) {
                    DMMotor_joint3.pos = uint_to_float(DMMotor_joint3.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint3.vel = uint_to_float(DMMotor_joint3.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint3.tor = uint_to_float(DMMotor_joint3.tor_int, params->T_MIN, params->T_MAX, 12);
                    DMMotor_joint3.rx_ms = frame.arrival_ms;
                    /* 位置解析完成后才把这帧标为可用于闭环。 */
                    DMM_J3_RecordFeedback(DMMotor_joint3.err);
                }
                xTaskResumeAll();
                break;
            case CAN_joint4_REC_ID:
                if (frame.len != 8U || (frame.data[0] & 0x0FU) != CAN_joint4_MOTOR_ID)
                    break;
                vTaskSuspendAll();
                get_DMMotor_measure(&DMMotor_joint4, frame.data);
                params = get_motor_params(DM6220_ID);
                if (params) {
                    DMMotor_joint4.pos = uint_to_float(DMMotor_joint4.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_joint4.vel = uint_to_float(DMMotor_joint4.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_joint4.tor = uint_to_float(DMMotor_joint4.tor_int, params->T_MIN, params->T_MAX, 12);
                    DMMotor_joint4.rx_ms = frame.arrival_ms;
                }
                xTaskResumeAll();
                break;
            case CAN_jiazhuan_REC_ID:
                get_DMMotor_measure(&DMMotor_jiazhuan, frame.data);
                params = get_motor_params(DMJIAZHUAN_ID);
                if (params) {
                    DMMotor_jiazhuan.pos = uint_to_float(DMMotor_jiazhuan.pos_int, params->P_MIN, params->P_MAX, 16);
                    DMMotor_jiazhuan.vel = uint_to_float(DMMotor_jiazhuan.vel_int, params->V_MIN, params->V_MAX, 12);
                    DMMotor_jiazhuan.tor = uint_to_float(DMMotor_jiazhuan.tor_int, params->T_MIN, params->T_MAX, 12);
                }
                break;
            default: break;
        }
    }

    /* 处理CAN2接收缓冲区（底盘3508电机） */
    while (CAN_RingBuf_Read(&can2_rx_buf, &frame) == 0) {
        process_cnt++;
        switch (frame.std_id) {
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

