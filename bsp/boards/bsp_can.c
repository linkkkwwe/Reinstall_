#include "bsp_can.h"
#include "dm_motor_ctrl.h"
#include "can_buffer.h"
CAN_RxFrame_TypeDef CAN1_RxInstance;
/**
************************************************************************
* @brief:      	can_bsp_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/

void bsp_can_init(void)
{
    can_filter_init(); // 只配置滤波器，不启动CAN
//    HAL_CAN_Start(&hcan1); // 启动CAN（仅一次）
//    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING); // 使能中断（仅一次）
  //对can1，can2发送接收缓存区进行初始化
    CAN_RingBuf_Init(&can1_tx_buf);
    CAN_RingBuf_Init(&can2_tx_buf);
    CAN_RingBuf_Init(&can1_rx_buf);
    CAN_RingBuf_Init(&can2_rx_buf);



}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);


    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}
///**
//************************************************************************
//* @brief:      	canx_bsp_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
//* @param:       hcan: CAN句柄
//* @param:       id: 	CAN设备ID
//* @param:       data: 发送的数据
//* @param:       len:  发送的数据长度
//* @retval:     	void
//* @details:    	发送数据
//************************************************************************
//**/
//uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
//{	
//	CAN_TxHeaderTypeDef	tx_header;
//	uint32_t tx_mailbox;
//	tx_header.StdId = id;
//	tx_header.ExtId = 0;
//	tx_header.IDE   = 0;
//	tx_header.RTR   = 0;
//	tx_header.DLC   = len;
//  /*找到空的发送邮箱，把数据发送出去*/
//	if(HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)tx_mailbox) != HAL_OK) {
//		if(HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)tx_mailbox) != HAL_OK) {
//			HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)tx_mailbox);
//    }
//  }
//  return 0;
//}

uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len) {
    if (hcan == NULL || data == NULL || len > 8) return 1;
    /* 将数据加入发送缓冲区，由CAN任务轮询发送 */
    return CAN_Send_Enqueue(hcan, id, data, len);
}


