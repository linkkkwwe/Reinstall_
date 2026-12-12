#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__
#include "main.h"
#include "can.h"


typedef struct {
		CAN_HandleTypeDef *hcan;
    CAN_RxHeaderTypeDef header;
    uint8_t 			Data[8];
}CAN_RxFrame_TypeDef;

typedef CAN_HandleTypeDef hcan_t;

void bsp_can_init(void);
void can_filter_init(void);
uint8_t canx_send_data(hcan_t *hcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t canx_receive(hcan_t *hcan, uint16_t *recid, uint8_t *buf);


#endif /* __CAN_BSP_H_ */

