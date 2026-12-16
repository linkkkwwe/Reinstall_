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
static uint32_t chassis_fb_ms[4];
static uint8_t chassis_fb_seen;

uint8_t CAN_ChassisGetFeedback(uint8_t wheel, int16_t *rpm, uint8_t *temp, uint32_t max_age_ms)
{
    uint32_t primask;
    uint8_t fresh;
    if (wheel >= 4U || rpm == NULL || temp == NULL) return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    fresh = ((chassis_fb_seen & (1U << wheel)) != 0U) &&
            ((uint32_t)(HAL_GetTick() - chassis_fb_ms[wheel]) <= max_age_ms);
    *rpm = motor_chassis[wheel].speed_rpm;
    *temp = motor_chassis[wheel].temperate;
    __set_PRIMASK(primask);
    return fresh;
}
const DMMotor_Params_t* get_motor_params(uint8_t motor_id);

/* 单个解码任务发布数据。旧指针接口继续保留，控制任务读取整组快照。 */
static ArmCanFeedback_t arm_feedback[5];
static DMMotor_measure_t * const arm_measure[5] = {
    &DMMotor_joint1, &DMMotor_joint2, &DMMotor_joint3, &DMMotor_joint4, &DMMotor_jiazhuan
};

void CAN_ArmReadFeedback(ArmCanFeedback_t out[5])
{
    uint32_t primask;
    if (out == NULL) return;
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(out, arm_feedback, sizeof(arm_feedback));
    __set_PRIMASK(primask);
}

/* 发送前再查一次，防止使能、运动帧排队期间失去反馈。 */
uint8_t CAN_ArmFeedbackInvalidMask(uint8_t mask, uint8_t state)
{
    uint8_t i, invalid = 0U;
    uint32_t now, primask = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    for (i = 0U; i < 5U; i++)
    {
        const ArmCanFeedback_t *fb = &arm_feedback[i];
        if ((mask & (1U << i)) == 0U) continue;
        if (fb->count == 0U || fb->fault != 0U || fb->motor.err > 1U ||
            (state <= 1U && fb->motor.err != state) ||
            (uint32_t)(now - fb->arrival_ms) > (fb->motor.err == 1U ? (i == 4U ? 40U : ARM_RUN_FEEDBACK_MS) : ARM_ENABLE_FEEDBACK_MS))
        {
            invalid |= (uint8_t)(1U << i);
        }
    }
    __set_PRIMASK(primask);
    return invalid;
}

uint8_t CAN_ArmFeedbackReady(uint8_t mask, uint8_t state)
{
    return CAN_ArmFeedbackInvalidMask(mask, state) == 0U;
}

/* 在中断中先锁存故障，不能等到任务解码，更不能被紧随的正常帧清掉。 */
static void arm_rx_fault(uint8_t i, uint8_t status)
{
    if (arm_feedback[i].fault == 0U) arm_feedback[i].fault = status;
    if (i == 2U && status <= 0x0FU) DMM_J3_LatchFault(status);
    CAN_ArmObserveState(i, status);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header = {0};
    CAN_Frame_t frame = {0};
    uint8_t index, status;

    frame.arrival_ms = HAL_GetTick();
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, frame.data) != HAL_OK) return;
    frame.hcan = hcan;
    frame.std_id = rx_header.IDE == CAN_ID_STD ? rx_header.StdId : rx_header.ExtId;
    frame.len = (uint8_t)rx_header.DLC;

    if (hcan == &hcan1 && frame.std_id >= CAN_joint1_REC_ID && frame.std_id <= CAN_jiazhuan_REC_ID)
    {
        index = (uint8_t)(frame.std_id - CAN_joint1_REC_ID);
        if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
            rx_header.DLC != 8U || (frame.data[0] & 0x0FU) != index + CAN_joint1_MOTOR_ID)
        {
            arm_rx_fault(index, 0xF0U);
            return;
        }
        status = frame.data[0] >> 4;
        if (status > 1U) arm_rx_fault(index, status);
        else CAN_ArmObserveState(index, status);

        if (CAN_RingBuf_Write(&can1_rx_buf, &frame) != 0U) arm_rx_fault(index, 0xF1U);
    }
    else if (hcan == &CHASSIS_CAN && rx_header.IDE == CAN_ID_STD &&
             rx_header.RTR == CAN_RTR_DATA && rx_header.DLC == 8U &&
             frame.std_id >= CAN_3508_M1_ID && frame.std_id <= CAN_3508_M4_ID)
    {
        CAN_RingBuf_Write(hcan == &hcan1 ? &can1_rx_buf : &can2_rx_buf, &frame);
    }
    /* HAL 在初始化时持续打开 FIFO0 通知，回调内不重复开关中断。 */
}

static void arm_decode_feedback(const CAN_Frame_t *frame)
{
    uint8_t index;
    uint32_t primask;
    DMMotor_measure_t motor = {0};
    const DMMotor_Params_t *params;
    ArmCanFeedback_t *fb;
    if (frame->std_id < CAN_joint1_REC_ID || frame->std_id > CAN_jiazhuan_REC_ID) return;
    index = (uint8_t)(frame->std_id - CAN_joint1_REC_ID);
    if (frame->len != 8U || (frame->data[0] & 0x0FU) != index + CAN_joint1_MOTOR_ID) return;

    /* 参数表按控制 ID 索引。先在局部变量内换算，关中断期间只发布结果。 */
    get_DMMotor_measure(&motor, frame->data);
    params = get_motor_params(motor.id);
    if (params == NULL) return;
    motor.pos = uint_to_float(motor.pos_int, params->P_MIN, params->P_MAX, 16);
    motor.vel = uint_to_float(motor.vel_int, params->V_MIN, params->V_MAX, 12);
    motor.tor = uint_to_float(motor.tor_int, params->T_MIN, params->T_MAX, 12);

    primask = __get_PRIMASK();
    __disable_irq();
    fb = &arm_feedback[index];
    fb->motor = motor;
    fb->arrival_ms = frame->arrival_ms;
    if (++fb->count == 0U) fb->count = 1U;
    *arm_measure[index] = motor;
    if (motor.id == CAN_joint3_MOTOR_ID)
    {
        DMM_J3_RecordFeedback(motor.err);
        g_dm_j3_diag.last_feedback_ms = frame->arrival_ms;
    }
    __set_PRIMASK(primask);
}

/* 仅由 can_process_task 消费，限制每轮工作量，避免接收流量一直占用任务。 */
static void chassis_decode_feedback(const CAN_Frame_t *frame)
{
    uint8_t i = (uint8_t)(frame->std_id - CAN_3508_M1_ID);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    get_motor_measure(&motor_chassis[i], frame->data);
    chassis_fb_ms[i] = frame->arrival_ms;
    chassis_fb_seen |= (uint8_t)(1U << i);
    __set_PRIMASK(primask);

}

uint8_t CAN_RxBuf_Process(void)
{
    CAN_Frame_t frame;
    uint16_t count = 0U;
    uint16_t n;
    for (n = 0U; n < CAN_TX_BUF_SIZE && CAN_RingBuf_Read(&can1_rx_buf, &frame) == 0U; n++)
    {
        if (frame.std_id >= CAN_3508_M1_ID && frame.std_id <= CAN_3508_M4_ID)
            chassis_decode_feedback(&frame);
        else
            arm_decode_feedback(&frame);
        count++;
    }
    for (n = 0U; n < CAN_TX_BUF_SIZE && CAN_RingBuf_Read(&can2_rx_buf, &frame) == 0U; n++)
    {
        chassis_decode_feedback(&frame);
        count++;
    }
    return (uint8_t)(count > 255U ? 255U : count);
}

void can_process_task(void const *pvParameters)
{
    /* main 已先执行 bsp_can_init，立即处理启动时的失能请求。 */
    while (1)
    {
        CAN_RxBuf_Process();
        CAN_TxBuf_Process(&hcan1, &can1_tx_buf);
        CAN_TxBuf_Process(&hcan2, &can2_tx_buf);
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
