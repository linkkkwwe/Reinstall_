#ifndef ANGLE_TO_RAD_H
#define ANGLE_TO_RAD_H
#include "main.h"
fp32 ecd_to_range_limited(uint16_t ecd, uint16_t ecd_min, uint16_t ecd_max, fp32 rad_min, fp32 rad_max);
fp32 ecd_to_range_unlimited(uint16_t ecd, uint16_t ecd_min, uint16_t ecd_max, fp32 rad_min, fp32 rad_max);
#endif 
