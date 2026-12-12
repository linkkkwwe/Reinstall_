#ifndef BSP_RC_ARM_H
#define BSP_RC_ARM_H
#include "struct_typedef.h"

extern void Arm_rc_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
//extern void ARM_rc_unable();
extern void ARM_rc_restart(uint16_t dma_buf_num);

#endif

