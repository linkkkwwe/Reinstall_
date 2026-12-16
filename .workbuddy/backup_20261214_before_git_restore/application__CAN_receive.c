#include "CAN_receive.h"
#include "main.h"
#include "DMMotor.h"
#include "dm_motor_drv.h"
#include "can_buffer.h"
#include "cmsis_os.h"
#include "bsp_can.h"
extern CAN_HandleTypeDef hcan2;
extern CAN_HandleTypeDef hcan1;

/* 电机变量声明 */
 DMMotor_measure_t DMMotor_joint1,DMMotor_joint2,DMMotor_joint3,DMMotor_joint4,DMMotor_jiazhuan;
 motor_measure_t motor_chassis[4];
const DMMotor_Params_t* get_motor_params(uint8_t motor_id);

//回调函数
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    CAN_Frame_t frame = {0};

    /* 读取FIFO中的数据 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA || rx_header.DLC > sizeof(frame.data))
        {
            return;
        }
        if (hcan == &hcan1 && rx_header.StdId == CAN_joint3_REC_ID &&
            rx_header.DLC == sizeof(frame.data) && (rx_data[0] & 0x0FU) == CAN_joint3_MOTOR_ID)
        {
            DMM_J3_LatchFault((uint8_t)(rx_data[0] >> 4));
        }
        frame.arrival_ms = HAL_GetTick();
        frame.hcan = hcan;
        frame.std_id = rx_header.StdId;
        frame.len = rx_header.DLC;
        memcpy(frame.data, rx_data, rx_header.DLC); 

        /* 根据CAN句柄加入对应接收缓冲区 */
        if (hcan == &hcan1) {
            CAN_RingBuf_Write(&can1_rx_buf, &frame);
        } else if (hcan == &hcan2) {
            CAN_RingBuf_Write(&can2_rx_buf, &frame);
        }
    }

    /* 重新使能接收中断 */
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}
//发送两个缓冲区的数据

void can_process_task(void const *pvParameters) {
    vTaskDelay(100);  // 等待CAN外设初始化完成

    while (1) {
        /* 1. 处理CAN1/CAN2发送缓冲区 */
        /* 避免停机清队与邮箱满时退回队头交错，保留 CAN 中断。 */
        vTaskSuspendAll();
        CAN_TxBuf_Process(&hcan1, &can1_tx_buf);
        xTaskResumeAll();
        CAN_TxBuf_Process(&hcan2, &can2_tx_buf);

        /* 2. 处理接收缓冲区数据（解析电机参数） */
        CAN_RxBuf_Process();

        /* 3. 任务延时（1ms，根据需求调整） */
        vTaskDelay(1);
    }
}



/* 保留原有电机数据指针获取函数，无需修改 */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i) {
    return &motor_chassis[(i & 0x03)];
}
const DMMotor_measure_t *get_DM_joint1_motor_measure_point() { return &DMMotor_joint1; }
const DMMotor_measure_t *get_DM_joint2_motor_measure_point() { return &DMMotor_joint2; }
const DMMotor_measure_t *get_DM_joint3_motor_measure_point() { return &DMMotor_joint3; }
const DMMotor_measure_t *get_DM_joint4_motor_measure_point() { return &DMMotor_joint4; }
const DMMotor_measure_t *get_DM_jiazhuan_motor_measure_point() { return &DMMotor_jiazhuan; }
