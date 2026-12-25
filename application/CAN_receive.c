#include "CAN_receive.h"
#include "main.h"
#include "DMMotor.h"
#include "feed_4310.h"
#include "wheel_bench.h"
#include "feed_speed_debug.h"
#include "remote_control.h"
#include "dm_motor_drv.h"
#include "can_buffer.h"
#include "cmsis_os.h"
#include "bsp_can.h"
extern CAN_HandleTypeDef hcan2;
extern CAN_HandleTypeDef hcan1;

/* 电机变量声明 */
 DMMotor_measure_t DMMotor_joint1,DMMotor_joint2,DMMotor_joint3,DMMotor_joint4,DMMotor_jiazhuan;
 motor_measure_t motor_chassis[4];
volatile arm_can_diag_t arm_can_diag;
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
        frame.rx_time_ms = HAL_GetTick();
        frame.std_id = rx_header.StdId;
        frame.len = rx_header.DLC;
        memcpy(frame.data, rx_data, rx_header.DLC); 

        /* 根据CAN句柄加入对应接收缓冲区 */
        if (hcan == &hcan1) {
            ++arm_can_diag.rx_count;
            if (CAN_RingBuf_Write(&can1_rx_buf, &frame) != 0U)
                ++arm_can_diag.rx_drop;
        } else if (hcan == &hcan2) {
            CAN_RingBuf_Write(&can2_rx_buf, &frame);
        }
    }

    /* 重新使能接收中断 */
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}
/* J4 / 夹爪静止时 pos 可以一直不变。缺帧时复用驱动的 0x7FF 只读请求，
   不用反复使能来获取位置。正常应答时不另外增加查询。 */
static void dm_feedback_check(volatile arm_dm_diag_t *diag, uint16_t id,
                              uint32_t now, uint32_t *last_poll)
{
    diag->age_ms = diag->feedback_count ? (uint32_t)(now - diag->last_feedback_ms) : 0xFFFFFFFFU;
    if (diag->age_ms >= 50U && (uint32_t)(now - *last_poll) >= 50U)
    {
        *last_poll = now;
        ++diag->poll_count;
        read_motor_ctrl_fbdata(id);
    }
}

// 收发队列唯一消费者

void can_process_task(void const *pvParameters) {
    uint32_t j4_poll = 0U, grip_poll = 0U, now;
    vTaskDelay(100);  // 等待CAN外设初始化完成

    while (1) {
        /* 1. 处理CAN1/CAN2发送缓冲区 */
        CAN_TxBuf_Process(&hcan1, &can1_tx_buf);
        CAN_TxBuf_Process(&hcan2, &can2_tx_buf);

        /* 2. 处理接收缓冲区数据（解析电机参数） */
        CAN_RxBuf_Process();
        now = HAL_GetTick();
        /* 右拨杆中档 -> PB14 高电平，其他档拉低。 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14,
            (get_remote_control_point()->rc.s[1] == RC_SW_MID) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        wheel_bench_tick(now);
        feed_speed_debug_tick(now);
        feed_tick(now);
        arm_can_diag.esr = hcan1.Instance->ESR;
        dm_feedback_check(&arm_can_diag.j4, CAN_joint4_MOTOR_ID, now, &j4_poll);
        dm_feedback_check(&arm_can_diag.grip, CAN_jiazhua_MOTOR_ID, now, &grip_poll);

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
