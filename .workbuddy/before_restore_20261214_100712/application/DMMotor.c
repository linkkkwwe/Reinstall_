#include "DMMotor.h"
#include "main.h"
#include "bsp_can.h"
#include "dm_motor_drv.h"  // 包含float_to_uint/uint_to_float函数
#include "can_buffer.h"
// -------------------------- 核心：电机参数表（2026-11-24 二次更正：J2/J3=4340） --------------------------
// 实际装机：J2(0x02)=4340、J3(0x03)=4340、夹爪(0x05)=4340 —— 三者串口实测 P±12.5 / V±10 / T±28
//           J1(0x01)=4310（腰）、J4(0x04)=4310（腕）
// [!] 槽位名（DM4310_ID/DM6220_ID/...）沿用旧宏名，只按 CAN ID 索引，勿改名勿删行。
// [!] P/V/T 量程必须与每颗电机寄存器 0x15(PMAX)/0x16(VMAX)/0x17(TMAX) 一字不差，
//     用达妙调试助手逐颗 Read Param 核对，不一致就改寄存器或改这张表。
//     本机实测：4340 = P±12.5 / V±10 / T±28；4310 = P±12.5 / V±30 / T±10。
// [!] 注意：J1/J4 现为 4310，P_MAX=12.5 表示不了 ±4π(≈12.566rad) 的满行程——
//     J1/J4 行程若真要超出 ±12.5rad，需把对应电机 PMAX 寄存器与本表 P_MAX 同时调大；
//     行程在 ±12.5rad 内则不用动。
const DMMotor_Params_t dmmotor_params_table[] = {
[DM4310_ID] = {    // DM-J4310（关节1 腰）
				.P_MIN = -12.5f,
				.P_MAX = 12.5f,
				.V_MIN = -30.0f,
				.V_MAX = 30.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -10.0f,
				.T_MAX = 10.0f,
		},
    [DM10010_ID] = {   // DM-J4340（关节2 肩，减速比40，峰值28Nm）
				.P_MIN = -12.5f,
				.P_MAX = 12.5f,
				.V_MIN = -10.0f,
				.V_MAX = 10.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -28.0f,
				.T_MAX = 28.0f,
    },
    [DM8009_ID] = {    // DM-J4340（关节3 肘）
				.P_MIN = -12.5f,
				.P_MAX = 12.5f,
				.V_MIN = -10.0f,
				.V_MAX = 10.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -28.0f,
				.T_MAX = 28.0f,
    },
    [DM6220_ID] = {    // DM-J4310（关节4 腕）
				.P_MIN = -12.5f,
				.P_MAX = 12.5f,
				.V_MIN = -30.0f,
				.V_MAX = 30.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -10.0f,
				.T_MAX = 10.0f,
    },
    [DMJIAZHUAN_ID] = { // 夹爪 DM-J4340（实测 P±12.5/V±10/T±28，与表一致）
                        // 夹持力不再靠 T 量程限制（tor 恒 0），靠 kp 与目标余量控制
    	  .P_MIN = -12.5f,
				.P_MAX = 12.5f,
				.V_MIN = -10.0f,
				.V_MAX = 10.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -28.0f,
				.T_MAX = 28.0f,
    },
};


 const DMMotor_Params_t* get_motor_params(uint8_t motor_id) {
    
       
	  // 增加参数合法性检查，避免数组越界
    if (motor_id >= sizeof(dmmotor_params_table)/sizeof(dmmotor_params_table[0])) {
        return NULL; 
    }  
      return &dmmotor_params_table[motor_id];
}

/* J3 故障后保持锁定，冷却并排除故障后由操作者重新上电。 */
#define J3_FEEDBACK_TIMEOUT_MS 100U
#define J3_FEEDBACK_POLL_MS     50U
#define J3_STATUS_ENABLED       1U
#define J3_FIRST_FAULT          8U

volatile DMM_J3_Diagnostics g_dm_j3_diag;

void DMM_J3_LatchFault(uint8_t status)
{
    if (status >= J3_FIRST_FAULT && g_dm_j3_diag.latched_fault == 0U)
    {
        g_dm_j3_diag.latched_fault = status;
    }
}

void DMM_J3_RecordFeedback(uint8_t status)
{
    g_dm_j3_diag.status = status;
    g_dm_j3_diag.last_feedback_ms = HAL_GetTick();
    g_dm_j3_diag.feedback_count++;
}

uint8_t DMM_J3_FeedbackReady(void)
{
    const uint32_t last_feedback = g_dm_j3_diag.last_feedback_ms;
    return g_dm_j3_diag.latched_fault == 0U &&
           g_dm_j3_diag.feedback_count != 0U &&
           g_dm_j3_diag.status == J3_STATUS_ENABLED &&
           (uint32_t)(HAL_GetTick() - last_feedback) <= J3_FEEDBACK_TIMEOUT_MS;
}

static void j3_poll_feedback(void)
{
    static uint32_t last_poll_ms;
    const uint32_t now = HAL_GetTick();
    if (g_dm_j3_diag.latched_fault == 0U &&
        (g_dm_j3_diag.poll_requests == 0U ||
         (uint32_t)(now - last_poll_ms) >= J3_FEEDBACK_POLL_MS))
    {
        /* 复用旧驱动的只读反馈请求，等待反馈期间不发送 MIT 运动指令。 */
        last_poll_ms = now;
        g_dm_j3_diag.poll_requests++;
        read_motor_ctrl_fbdata(CAN_joint3_MOTOR_ID);
    }
}

static uint8_t is_special_command(const uint8_t data[8])
{
    uint8_t i;
    for (i = 0U; i < 7U; ++i)
    {
        if (data[i] != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

uint8_t DMM_J3_AllowTx(const uint8_t *data, uint8_t len)
{
    if (len != 8U)
    {
        return 0U;
    }
    if (is_special_command(data))
    {
        /* 失能帧允许发送。故障锁定后屏蔽已排队的重新使能。 */
        return data[7] == 0xFDU || g_dm_j3_diag.latched_fault == 0U;
    }
    return DMM_J3_FeedbackReady();
}

void DMM_J3_RecordMailbox(const uint8_t data[8])
{
    if (!is_special_command(data))
    {
        g_dm_j3_diag.last_mailbox_pos_raw = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
        g_dm_j3_diag.mailbox_count++;
    }
}

// -------------------------- 模式控制函数 --------------------------
void DMM_enable_motor_mode(uint16_t motor_id, uint16_t mode_id) {
    if (motor_id == CAN_joint3_MOTOR_ID && g_dm_j3_diag.latched_fault != 0U)
    {
        return;
    }
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}

void DMM_disable_motor_mode(uint16_t motor_id, uint16_t mode_id) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}

void DMM_save_pos_zero(uint16_t motor_id, uint16_t mode_id) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}


void DMM_mit_ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float tor) {
    uint8_t data[8];
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id + MIT_MODE;

    // 获取当前电机参数
    if (motor_id < CAN_joint1_MOTOR_ID || motor_id > CAN_jiazhua_MOTOR_ID) return;
    const DMMotor_Params_t* params = get_motor_params((uint8_t)motor_id);
    if (params == NULL) return;
    if (motor_id == CAN_joint3_MOTOR_ID && !DMM_J3_FeedbackReady())
    {
        j3_poll_feedback();
        return;
    }

    /* 避免错误范围或非数值在浮点转无符号整型时回绕。 */
    if (!(pos >= params->P_MIN && pos <= params->P_MAX &&
          vel >= params->V_MIN && vel <= params->V_MAX &&
          tor >= params->T_MIN && tor <= params->T_MAX &&
          kp >= params->KP_MIN && kp <= params->KP_MAX &&
          kd >= params->KD_MIN && kd <= params->KD_MAX)) return;
    pos_tmp = float_to_uint(pos, params->P_MIN, params->P_MAX, 16);
    vel_tmp = float_to_uint(vel, params->V_MIN, params->V_MAX, 12);
    tor_tmp = float_to_uint(tor, params->T_MIN, params->T_MAX, 12);
    kp_tmp  = float_to_uint(kp,  params->KP_MIN, params->KP_MAX, 12);
    kd_tmp  = float_to_uint(kd,  params->KD_MIN, params->KD_MAX, 12);


    data[0] = (pos_tmp >> 8);
    data[1] = (uint8_t)(pos_tmp & 0xFFU);
    data[2] = (vel_tmp >> 4);
    data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    data[4] = (uint8_t)(kp_tmp & 0xFFU);
    data[5] = (kd_tmp >> 4);
    data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    data[7] = (uint8_t)(tor_tmp & 0xFFU);
    
       
    const uint8_t result = canx_send_data(&hcan1, id, data, 8);
    if (motor_id == CAN_joint3_MOTOR_ID)
    {
        if (result == 0U)
        {
            g_dm_j3_diag.queued_count++;
        }
        else
        {
            g_dm_j3_diag.queue_full_count++;
        }
    }
}

// -------------------------- 位置速度模式函数 --------------------------
void DMM_pos_ctrl(uint16_t motor_id, float pos, float vel) {
    uint16_t id = motor_id + POS_MODE;
    uint8_t* pbuf = (uint8_t*)&pos;
    uint8_t* vbuf = (uint8_t*)&vel;
    uint8_t data[8] = {
        *pbuf, *(pbuf+1), *(pbuf+2), *(pbuf+3),
        *vbuf, *(vbuf+1), *(vbuf+2), *(vbuf+3)
    };
    canx_send_data(&DMMotor_CAN, id, data, 8);
}
