#include "chassic_behaviour.h"
#include "jiazhua_State.h"
#include "remote_control.h"

chassic_behaviour_e chassis_behaviour_mode = CHASSIS_ZERO_FORCE;

static void chassis_zero_force_control(fp32 *vx, fp32 *vy, fp32 *wz, chassis_move_t *chassis_move);
static void chassis_open_set_control(fp32 *vx, fp32 *vy, fp32 *wz, chassis_move_t *chassis_move);

void chassic_behavior_mode_set(chassis_move_t *chassis_move_set_mode)
{
    if (chassis_move_set_mode == NULL || chassis_move_set_mode->chassis_RC == NULL) return;

    uint16_t key = chassis_move_set_mode->chassis_RC->key.v;

    if (key & KEY_PRESSED_OFFSET_B||chassis_move_set_mode->chassis_RC->custom_l)
        chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
    else if (key & KEY_PRESSED_OFFSET_G||chassis_move_set_mode->chassis_RC->custom_r)
        chassis_behaviour_mode = CHASSIS_GO;
    else if (key & KEY_PRESSED_OFFSET_X)
        chassis_behaviour_mode = CHASSIS_jiazhua_ON;

    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
        chassis_move_set_mode->chassis_mode = CHASSIS_VECTOR_NO_FORCE;
    else
        chassis_move_set_mode->chassis_mode = CHASSIS_VECTOR_CONTROL;
}

void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *wz_set, chassis_move_t *chassis_move_rc_to_vector)
{
    if (!vx_set || !vy_set || !wz_set || !chassis_move_rc_to_vector) return;

    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
        chassis_zero_force_control(vx_set, vy_set, wz_set, chassis_move_rc_to_vector);
    else
        chassis_open_set_control(vx_set, vy_set, wz_set, chassis_move_rc_to_vector);
}

static void chassis_zero_force_control(fp32 *vx, fp32 *vy, fp32 *wz, chassis_move_t *chassis_move)
{
    *vx = 0.0f; *vy = 0.0f; *wz = 0.0f;
}

static void chassis_open_set_control(fp32 *vx_set, fp32 *vy_set, fp32 *wz_set, chassis_move_t *chassis_move)
{
    if (chassis_move->chassis_RC == NULL) return;

    uint16_t key = chassis_move->chassis_RC->key.v;

	
	  chassis_rc_to_control_vector(vx_set, vy_set, chassis_move);
    *wz_set = -CHASSIS_WZ_RC_SEN * chassis_move->chassis_RC->dial;
	
//    *vy_set = (key & KEY_PRESSED_OFFSET_D) ? chassis_move->vy_min_speed :
//              (key & KEY_PRESSED_OFFSET_A) ? chassis_move->vy_max_speed : 0.0f;
//    *vx_set = (key & KEY_PRESSED_OFFSET_W) ? chassis_move->vx_max_speed :
//              (key & KEY_PRESSED_OFFSET_S) ? chassis_move->vx_min_speed : 0.0f;

    if (key & KEY_PRESSED_OFFSET_E)
        *wz_set = 2.0f;
    else if (key & KEY_PRESSED_OFFSET_Q)
        *wz_set = -2.0f;

}

