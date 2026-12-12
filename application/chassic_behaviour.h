#ifndef CHASSIC_BEHAVIOUR_H
#define CHASSIC_BEHAVIOUR_H
#include "struct_typedef.h"
#include "chassic_task.h"


#define CHASSIS_X_CHANNEL 2
//the channel num of controlling horizontal speed
//左右的遥控器通道号码
#define CHASSIS_Y_CHANNEL 3

//in some mode, can use remote control to control rotation speed
//在特殊模式下，可以通过遥控器控制旋转
#define CHASSIS_WZ_CHANNEL 4
extern bool_t jiazhua_State(void);
typedef enum
{
  CHASSIS_ZERO_FORCE,
  CHASSIS_GO,
  CHASSIS_jiazhua_ON,
}chassic_behaviour_e;
#define CHASSIS_MODE_CHANNEL 1//左边
#define CHASSIS_OPEN_RC_SCALE 10 
extern chassic_behaviour_e chassis_behaviour_mode;  // 声明
void chassic_behavior_mode_set(chassis_move_t *chassis_move_set_mode);
void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set, chassis_move_t *chassis_move_rc_to_vector);
#endif
