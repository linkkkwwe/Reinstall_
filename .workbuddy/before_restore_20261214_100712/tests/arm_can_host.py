"""PC-only CAN regression tests. Run with python tests/arm_can_host.py (MSVC 2022).

The firmware stays in place. Compile its GBK sources as UTF-8 copies under TEMP.
Each scenario gets a fresh process to reset all static variables and fault latches.
"""
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
SOURCES = (
    "application/CAN_receive.c", "application/DMMotor.c", "application/DJIMotor.c",
    "bsp/boards/can_buffer.c", "bsp/boards/bsp_can.c", "Inc/dm_motor_drv.c",
)
HEADERS = ("application/struct_typedef.h",)

HAL = r"""
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define __packed
#define PI 3.14159265358979323846f
#define pdMS_TO_TICKS(n) (n)
#define ENABLE 1
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_RX_FIFO0 0U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U
#define CAN_TSR_TME0 (1U << 26)
#define CAN_TSR_TME1 (1U << 27)
#define CAN_TSR_TME2 (1U << 28)
#define CAN_TSR_TME (7U << 26)
#define CAN_TSR_RQCP0 1U
#define CAN_TSR_TXOK0 2U
#define CAN_TSR_TERR0 8U
#define CAN_FLAG_RQCP0 0U
#define CAN_FLAG_RQCP1 8U
#define CAN_FLAG_RQCP2 16U
#define __HAL_CAN_CLEAR_FLAG(h, flag) ((h)->Instance->TSR &= ~(15U << (flag)))

#define CAN_TI0R_STID_Pos 21U
#define CAN_TI0R_STID (0x7ffU << CAN_TI0R_STID_Pos)
#define CAN_TI0R_IDE 4U
#define CAN_TI0R_RTR 2U
typedef struct { uint32_t TIR; } CAN_TxMailBox_TypeDef;
typedef struct { uint32_t TSR; CAN_TxMailBox_TypeDef sTxMailBox[3]; } CAN_TypeDef;
typedef struct { CAN_TypeDef *Instance; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {
    uint32_t FilterActivation, FilterMode, FilterScale, FilterIdHigh, FilterIdLow,
        FilterMaskIdHigh, FilterMaskIdLow, FilterBank, FilterFIFOAssignment,
        SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
extern CAN_HandleTypeDef hcan1, hcan2;
extern uint32_t host_tick, host_irq;
#define __get_PRIMASK() host_irq
#define __disable_irq() (host_irq = 1U)
#define __set_PRIMASK(x) (host_irq = (x))
#define HAL_GetTick() host_tick
#define vTaskDelay(ms) abort()
#define HAL_CAN_Start(h) ((void)0)
#define HAL_CAN_ConfigFilter(h, f) ((void)(f))
#define HAL_CAN_ActivateNotification(h, irq) ((void)0)
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t, CAN_RxHeaderTypeDef *, uint8_t *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *, const uint8_t *, uint32_t *);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *);
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *, uint32_t);
"""

TEST = r"""
#include "CAN_receive.h"
#include "can_buffer.h"
#include "dm_motor_drv.h"
#include <stdio.h>

// Avoid the interactive assertion dialog on Windows. Always check release builds too.
#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s failed (host_tick=%u)\n", __func__, __LINE__, #x, host_tick); \
    exit(1); } } while (0)

uint32_t host_tick = 100U, host_irq;
static CAN_TypeDef can1 = {CAN_TSR_TME, {{0}}}, can2 = {CAN_TSR_TME, {{0}}};
CAN_HandleTypeDef hcan1 = {&can1}, hcan2 = {&can2};
static CAN_RxHeaderTypeDef header;
static uint8_t payload[8] = {0, 0x80, 0x08, 0x80, 0x18, 0x02, 32, 35};
static const uint8_t motion[8] = {0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
static const uint8_t enable[8] = {255,255,255,255,255,255,255,0xfc};
static const uint8_t disable[8] = {255,255,255,255,255,255,255,0xfd};
static unsigned poll_only, reply_mask, dropped;
static unsigned moved, enabled, stopped, stops, polls, aborted;
static unsigned stop_id[3];
static int reject_tx, fail_on_submit;
static uint8_t chassis_tx[8];

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
                                        CAN_RxHeaderTypeDef *rx, uint8_t *data) {
    *rx = header;
    memcpy(data, payload, 8);
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *h) {
    uint32_t n = 0;
    for (unsigned i = 0; i < 3; ++i)
        if (h->Instance->TSR & (CAN_TSR_TME0 << i)) ++n;
    return n;
}

// Three bxCAN mailboxes. Only finish() or an abort releases a pending slot.
static void finish(uint32_t mask, uint32_t result) {
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t empty = CAN_TSR_TME0 << i;
        if ((mask & (1U << i)) && !(can1.TSR & empty))
            can1.TSR |= empty | ((CAN_TSR_RQCP0 | result) << (8 * i));
    }
}

uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *h, uint32_t mask) {
    return (h->Instance->TSR & (mask << 26U)) != (mask << 26U);
}

HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mask) {
    if (h == &hcan2) {
        if (HAL_CAN_IsTxMessagePending(h, mask)) ++aborted;
        can2.TSR |= mask << 26U;
        return HAL_OK;
    }
    CHECK(h == &hcan1);
    if (HAL_CAN_GetTxMailboxesFreeLevel(h) < 3) ++aborted;
    finish(mask, 0);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *tx,
                                       const uint8_t *data, uint32_t *mailbox) {
    CHECK(tx->IDE == CAN_ID_STD && tx->RTR == CAN_RTR_DATA);
    if (tx->StdId == CAN_CHASSIS_ALL_ID) {
        CHECK(h == &CHASSIS_CAN && tx->DLC == 8U);
        unsigned slot = 0;
        while (slot < 3 && !(h->Instance->TSR & (CAN_TSR_TME0 << slot))) ++slot;
        CHECK(slot < 3);
        *mailbox = 1U << slot;
        h->Instance->TSR &= ~(CAN_TSR_TME0 << slot);
        h->Instance->sTxMailBox[slot].TIR = tx->StdId << CAN_TI0R_STID_Pos;
        memcpy(chassis_tx, data, sizeof(chassis_tx));
        return HAL_OK;
    }
    CHECK(h == &hcan1);
    if (reject_tx) return HAL_ERROR;
    if (fail_on_submit) {
        fail_on_submit = 0;
        CHECK(!(can1.TSR & CAN_TSR_TME0));
        finish(1, CAN_TSR_TERR0);
    }
    unsigned slot = 0;
    while (slot < 3 && !(can1.TSR & (CAN_TSR_TME0 << slot))) ++slot;
    CHECK(slot < 3);
    *mailbox = 1U << slot;
    can1.TSR &= ~((CAN_TSR_TME0 << slot) | (15U << (8 * slot)));
    can1.sTxMailBox[slot].TIR = tx->StdId << CAN_TI0R_STID_Pos;
    stop_id[slot] = 0;
    if (tx->StdId == 0x7ff) {
        CHECK(tx->DLC == 4 && ((data[2] == 0xcc && data[3] == 0) || data[2] == 0x33));
        if (poll_only && data[2]==0xcc && data[0]>=1 && data[0]<=5)
            reply_mask |= 1U << (data[0]-1);
        ++polls;
    } else {
        CHECK(tx->StdId >= 1 && tx->StdId <= 5 && tx->DLC == 8);
        unsigned mask = 1U << (tx->StdId - 1);
        if (!memcmp(data, disable, 8)) {
            stopped |= mask;
            stop_id[slot] = tx->StdId;
            ++stops;
        }
        else if (!memcmp(data, enable, 8)) enabled |= mask;
        else moved |= mask;
    }
    return HAL_OK;
}

static void process(void) { CAN_TxBuf_Process(&hcan1, &can1_tx_buf); }

static void drain(void) {
    for (unsigned i = 0; i < 8; ++i) {
        process();
        finish(7, CAN_TSR_TXOK0);
    }
    CHECK(!can1_tx_buf.count && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 3);
}

static void receive(unsigned id, unsigned state) {
    header.StdId = 0x10 + id;
    header.DLC = 8;
    payload[0] = (uint8_t)((state << 4) | id);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}

static void report(unsigned count, unsigned state) {
    for (unsigned i = 1; i <= count; ++i) receive(i, state);
    CAN_RxBuf_Process();
}

static void init_off(void) {
    CAN_ArmSetOutput(CAN_ARM_OFF);
    drain();
    CHECK(stops == 5 && stopped == 31 && !moved && !enabled);
    stopped = stops = 0;
}

static void start(unsigned mode) {
    unsigned n = mode == CAN_ARM_JOINTS ? 4 : 5;
    init_off();
    report(n, 0);
    CHECK(CAN_ArmClearOutputFault());
    CAN_ArmSetOutput(mode);
    for (unsigned i = 1; i <= n; ++i) DMM_enable_motor_mode((uint16_t)i, MIT_MODE);
    drain();
    CHECK(enabled == (1U << n) - 1 && !CAN_ArmOutputFault());
    enabled = 0;
    report(n, 1);
}

static void startup(void) {
    for (unsigned i = 1; i <= 5; ++i) {
        CHECK(CAN_Send_Enqueue(&hcan1, i, enable, 8) != 0);
        CHECK(CAN_Send_Enqueue(&hcan1, i, motion, 8) != 0);
    }
    CHECK(!CAN_ArmClearOutputFault());
    read_motor_ctrl_fbdata(1);
    read_motor_data(1, 1);
    write_motor_data(1, 0, 0, 0, 0, 0);
    save_motor_data(1, 0);
    DMM_pos_ctrl(1, 0, 0);
    DMM_save_pos_zero(1, MIT_MODE);
    drain();
    CHECK(polls == 2 && !enabled && !moved);
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    DMM_enable_motor_mode(1, MIT_MODE);
    drain();
    CHECK(!enabled && !moved);
}

static void rx_filter(void) {
    ArmCanFeedback_t fb[5];
    header.DLC = 8;
    payload[0] = 1;
    header.StdId = 0x11;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
    header.StdId = 0x16;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CAN_RxBuf_Process();
    CAN_ArmReadFeedback(fb);
    for (unsigned i = 0; i < 5; ++i) CHECK(!fb[i].count && !fb[i].fault);
    header.StdId = 0x11;
    payload[0] = 2;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    header.StdId = 0x12;
    header.DLC = 7;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    header.IDE = CAN_ID_EXT;
    header.ExtId = 0x13;
    receive(3, 0);
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_REMOTE;
    receive(4, 0);
    header.RTR = CAN_RTR_DATA;
    header.StdId = 0x15;
    payload[0] = 5;
    header.DLC = 9;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CAN_RxBuf_Process();
    CAN_ArmReadFeedback(fb);
    for (unsigned i = 0; i < 5; ++i) CHECK(!fb[i].count && fb[i].fault == 0xf0);
    report(5, 0);
    CHECK(!CAN_ArmClearOutputFault());
}

static void rx_timing(void) {
    ArmCanFeedback_t fb[5];
    host_tick = UINT32_MAX - 30;
    for (unsigned i = 1; i <= 5; ++i) receive(i, 0);
    host_tick += 80;
    host_irq = 1;  // Enter from an already masked caller.
    CAN_RxBuf_Process();
    CAN_ArmReadFeedback(fb);
    CHECK(host_irq == 1 && CAN_ArmFeedbackReady(31, 0));
    host_irq = 0;
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(fb[i].count == 1 && !fb[i].fault && fb[i].arrival_ms == UINT32_MAX - 30);
        CHECK(fb[i].motor.id == i + 1 && fb[i].motor.pos_int == 0x8008);
        CHECK(fb[i].motor.vel_int == 0x801 && fb[i].motor.tor_int == 0x802);
    }
    ++host_tick;
    CHECK(!CAN_ArmFeedbackReady(31, 0));
    report(4, 1);
    host_tick += 50;
    CHECK(CAN_ArmFeedbackReady(15, 1) && !CAN_ArmFeedbackReady(31, 1));
    ++host_tick;
    CHECK(!CAN_ArmFeedbackReady(15, 1));
}

static void chassis_feedback(void) {
    int16_t rpm = 0;
    uint8_t temp = 0;
    CHECK(!CAN_ChassisGetFeedback(1, &rpm, &temp, 30));
    header.StdId = 0x202;
    payload[2] = 0xff; payload[3] = 0x9c; payload[6] = 40;
    header.DLC = 7;
    HAL_CAN_RxFifo0MsgPendingCallback(&CHASSIS_CAN);
    CAN_RxBuf_Process();
    CHECK(!CAN_ChassisGetFeedback(1, &rpm, &temp, 30));
    header.DLC = 8;
    HAL_CAN_RxFifo0MsgPendingCallback(CHASSIS_USE_CAN1 ? &hcan2 : &hcan1);
    CAN_RxBuf_Process();
    CHECK(!CAN_ChassisGetFeedback(1, &rpm, &temp, 30));
    host_tick = UINT32_MAX-15;
    HAL_CAN_RxFifo0MsgPendingCallback(&CHASSIS_CAN);
    host_tick += 30;
    CAN_RxBuf_Process();
    CHECK(CAN_ChassisGetFeedback(1, &rpm, &temp, 30) && rpm==-100 && temp==40);
    CHECK(!CAN_ChassisGetFeedback(0, &rpm, &temp, 30));
    ++host_tick;
    CHECK(!CAN_ChassisGetFeedback(1, &rpm, &temp, 30));
}

static void chassis_can_route(void) {
    const int16_t current[4] = {0, -400, 0, 0};
    const uint8_t expected[8] = {0, 0, 0xfe, 0x70, 0, 0, 0, 0};
    uint32_t mailbox;
#if CHASSIS_USE_CAN1
    CAN_ArmSetOutput(CAN_ARM_OFF);
    process();
    CHECK(!CAN_TryChassisCurrent(current, &mailbox));
    drain();
#endif
    CHECK(CAN_TryChassisCurrent(current, &mailbox));
    CHECK(!memcmp(chassis_tx, expected, 8) && CAN_ChassisJogPending(mailbox));
    CHECK(CAN_CancelChassisJog(mailbox) && !CAN_ChassisJogPending(mailbox));
    CHECK(CAN_TryChassisCurrent(current, &mailbox));
    unsigned slot = mailbox==1 ? 0 : (mailbox==2 ? 1 : 2);
    CHASSIS_CAN.Instance->sTxMailBox[slot].TIR = 3U << CAN_TI0R_STID_Pos;
    CHECK(CAN_CancelChassisJog(mailbox));
    CHECK(HAL_CAN_IsTxMessagePending(&CHASSIS_CAN, mailbox));
}

static void rx_full(void) {
    ArmCanFeedback_t fb[5];
    for (unsigned i = 0; i <= CAN_TX_BUF_SIZE; ++i) receive(2, 0);
    CAN_ArmReadFeedback(fb);
    CHECK(fb[1].fault == 0xf1 && !fb[1].count);
    CAN_RxBuf_Process();
    CHECK(!CAN_ArmFeedbackReady(2, 0));
}

static void joints(void) {
    start(CAN_ARM_JOINTS);
    CHECK(CAN_Send_Enqueue(&hcan1, 5, enable, 8) != 0);
    CHECK(CAN_Send_Enqueue(&hcan1, 5, motion, 8) != 0);
    CHECK(CAN_Send_Enqueue(&hcan1, 1, motion, 7) != 0);
    CHECK(CAN_Send_Enqueue(&hcan1, 1 + POS_MODE, motion, 8) != 0);
    for (uint16_t i = 1; i <= 4; ++i) DMM_mit_ctrl(i, 0, 0, 0, 0, 0);
    drain();
    CHECK(moved == 15 && !enabled && g_dm_j3_diag.mailbox_count == 1);
}

static void stop(void) {
    start(CAN_ARM_WITH_GRIPPER);
    CHECK(!CAN_Send_Enqueue(&hcan1, 5, motion, 8));
    process();
    CHECK(moved == 16 && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3);
    moved = 0;
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    CAN_ArmSetOutput(CAN_ARM_OFF);
    CAN_ArmSetOutput(CAN_ARM_OFF);
    drain();
    CHECK(aborted && !moved && !enabled && stops == 5 && stopped == 31);
    CHECK(!CAN_ArmClearOutputFault());
    report(5, 0);
    CHECK(CAN_ArmClearOutputFault());
}

static void stop_during_enable(void) {
    init_off();
    report(4, 0);
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, enable, 8));
    CAN_ArmSetOutput(CAN_ARM_OFF);
    CHECK(!CAN_ArmClearOutputFault());  // Stop requests are still pending.
    drain();
    CHECK(!enabled && !moved && stopped == 31);
}

static void partial_enable(void) {
    init_off();
    report(4, 0);
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    report(3, 1);
    DMM_mit_ctrl(1, 0, 0, 0, 0, 0);
    drain();
    CHECK(!moved && !enabled);
}

static void gate_switch(void) {
    start(CAN_ARM_WITH_GRIPPER);
    CHECK(!CAN_Send_Enqueue(&hcan1, 5, motion, 8));
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    drain();
    CHECK(CAN_ArmOutputFault() && !moved && stopped == 31);
}

static void add_gripper(void) {
    start(CAN_ARM_JOINTS);
    receive(5, 0);
    CAN_RxBuf_Process();
    CAN_ArmSetOutput(CAN_ARM_WITH_GRIPPER);
    CHECK(!CAN_Send_Enqueue(&hcan1, 5, enable, 8));
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    drain();
    CHECK(!CAN_ArmOutputFault() && moved == 1 && enabled == 16);
    receive(5, 1);
    CAN_RxBuf_Process();
    CHECK(!CAN_Send_Enqueue(&hcan1, 5, motion, 8));
    drain();
    CHECK(!CAN_ArmOutputFault() && moved == 17);
}

static void missing_gripper(void) {
    start(CAN_ARM_JOINTS);
    CAN_ArmSetOutput(CAN_ARM_WITH_GRIPPER);
    CHECK(CAN_Send_Enqueue(&hcan1, 5, enable, 8) != 0);
    drain();
    CHECK(!enabled && !moved);
}

static void stale(void) {
    start(CAN_ARM_JOINTS);
    host_tick += 49;
    report(3, 1);
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    host_tick += 2;  // Only J4 has expired since the command was queued.
    drain();
    CHECK(CAN_ArmOutputFault() && !moved && stopped == 31);
    CHECK(g_arm_can_diag.cause==ARM_CAN_DETAIL_FEEDBACK && g_arm_can_diag.joint_mask==8);
}

static void motor_fault(void) {
    ArmCanFeedback_t fb[5];
    start(CAN_ARM_JOINTS);
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    receive(3, 9);
    receive(3, 1);
    CHECK(CAN_ArmOutputFault());  // Before the decoder task runs.
    CAN_RxBuf_Process();
    drain();
    CAN_ArmReadFeedback(fb);
    CHECK(!moved && stopped == 31 && fb[2].fault == 9 && g_dm_j3_diag.latched_fault == 9);
    CHECK(g_arm_can_diag.cause==ARM_CAN_DETAIL_RX_STATUS && g_arm_can_diag.joint_mask==4 &&
          g_arm_can_diag.rx_status==9);
    report(4, 0);
    CHECK(!CAN_ArmClearOutputFault());
}

static void lost_enable(void) {
    start(CAN_ARM_JOINTS);
    host_tick += 39;
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    receive(4, 0);
    receive(4, 1);
    CHECK(CAN_ArmOutputFault());
    CAN_RxBuf_Process();
    drain();
    CHECK(!moved && stopped == 31 && !CAN_ArmClearOutputFault());
    CHECK(g_arm_can_diag.cause==ARM_CAN_DETAIL_RX_STATUS && g_arm_can_diag.joint_mask==8 &&
          g_arm_can_diag.rx_status==0);
}

static void blocked_queue(void) {
    start(CAN_ARM_JOINTS);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(!CAN_Send_Enqueue(&hcan1, 2, motion, 8));
        host_tick += 4;
    }
    drain();  // Replacing a queued command must not restart its timeout.
    CHECK(CAN_ArmOutputFault() && !moved && stopped == 31);
}

static void mailbox_reuse(void) {
    start(CAN_ARM_JOINTS);
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    process();
    CHECK(moved == 1);
    CHECK(!CAN_Send_Enqueue(&hcan1, 2, motion, 8));
    fail_on_submit = 1;  // Previous slot fails after the driver's TSR read.
    process();
    CHECK(!fail_on_submit && CAN_ArmOutputFault() && aborted);
    drain();
    CHECK(stopped == 31);
}

static void disable_retry(void) {
    start(CAN_ARM_JOINTS);
    CAN_ArmSetOutput(CAN_ARM_OFF);
    unsigned failed = 0;
    for (unsigned i = 0; i < 12; ++i) {
        process();
        for (unsigned slot = 0; slot < 3; ++slot) {
            if (can1.TSR & (CAN_TSR_TME0 << slot)) continue;
            CHECK(stop_id[slot]);
            if (stop_id[slot] == 1) ++failed;
            finish(1U << slot, stop_id[slot] == 1 ? CAN_TSR_TERR0 : CAN_TSR_TXOK0);
        }
    }
    CHECK(failed == 3 && stops == 7 && stopped == 31 && CAN_ArmOutputFault());
    CHECK(!enabled && !moved);
}

static void tx_error(void) {
    start(CAN_ARM_JOINTS);
    CHECK(!CAN_Send_Enqueue(&hcan1, 1, motion, 8));
    process();
    CHECK(moved == 1);
    moved = 0;
    finish(7, CAN_TSR_TERR0);
    drain();
    CHECK(CAN_ArmOutputFault() && !moved && stopped == 31);
}

static void hal_error(void) {
    start(CAN_ARM_JOINTS);
    CHECK(!CAN_Send_Enqueue(&hcan1, 2, motion, 8));
    reject_tx = 1;
    process();
    reject_tx = 0;
    drain();
    CHECK(CAN_ArmOutputFault() && !moved && stopped == 31);
}

// Run real input parser, task, output driver and CAN queue together.
// Only RC, the timer and bxCAN peripherals are simulated.
#define CoreDebug_DHCSR_C_DEBUGEN_Msk 1U
static struct { uint32_t DHCSR; } debug_regs={1};
#define CoreDebug (&debug_regs)
#include "arm_safe.c"
#include "Arm_task.c"
#include "arm_control.c"
#include "arm_set_behaviour.c"
#include "jiazhua_State.c"
#include "Cacl_CRC.c"

static RC_ctrl_t remote;
static int hand_online;
static uint8_t sequence, button;
static int16_t angles[4] = {-910, -2180, 2350 + 310, -100};

uint8_t rc_get_snapshot(RC_ctrl_t *out, uint32_t *ms) {
    *out = remote;
    *ms = host_tick;
    return !ARM_MASTER_ONLY;
}

static void send_hand(void) {
    uint8_t f[39] = {0xa5,30,0,0,0,2,3};
    f[3] = sequence++;
    for (unsigned i = 0; i < 4; i++) {
        f[7+i*2] = (uint8_t)((uint16_t)angles[i] >> 8);
        f[8+i*2] = (uint8_t)angles[i];
    }
    f[16] = button;
    Append_CRC8_Check_Sum(f, 5);
    Append_CRC16_Check_Sum(f, 39);
    arm_frame_parse(f, 39);
}

static void simulate(unsigned ms) {
    /* Initial motor positions match the default hand pose and current calibration. */
    static const int16_t aligned_ecd[4] = {-100, -2180, 910, 310};
    float pos[5];
    for (unsigned i = 0; i < 4; ++i)
        pos[i] = arm_param[i].offset + arm_param[i].dir * aligned_ecd[i] * (2.0f * PI / 4096.0f);
    pos[4] = -1.2f;
    for (unsigned n = 0; n < ms; n++) {
        ++host_tick;
        finish(7, CAN_TSR_TXOK0);
        if (hand_online && host_tick % 20 == 0) send_hand();
        for (unsigned i = 0; i < 5; ++i) {
            if (!(ARM_JOINT_MASK & (1U<<i)) && (i!=4 || ARM_MASTER_ONLY)) continue;
            int on = (enabled & (1U << i)) != 0;
            if (poll_only) {
                if (!(reply_mask & (1U<<i))) continue;
                reply_mask &= ~(1U<<i);
                if (dropped == i+1) continue;
            } else if (host_tick % (on ? 2U : 20U)) continue;
            uint16_t p = (uint16_t)float_to_uint(pos[i], -12.5f, 12.5f, 16);
            payload[1] = (uint8_t)(p>>8);
            payload[2] = (uint8_t)p;
            receive(1+i, on);
        }
        CAN_RxBuf_Process();
        if (host_tick % 2 == 0) arm_process();
        process();
    }
}

static void full_cycle(void) {
    arm_control_init();
    arm_init();
    remote.rc.s[0] = RC_SW_MID;
    remote.rc.s[1] = RC_SW_UP;
    simulate(4200);
    CHECK(!enabled && !moved && stopped == 31);
    hand_online = 1;
#if !ARM_USE_WAIST
    angles[3]=1031;  // Master still emits a calibrated placeholder when hand ID 4 is absent.
#endif
    simulate(1000);
    CHECK(!enabled && !moved);
#if ARM_KEIL_ACTIVE
    CHECK(arm_diag.state==ARM_READY && arm_diag.keil_stage==1);
    arm_diag.keil_cmd=2; simulate(200); CHECK(!enabled && !moved);
    arm_diag.keil_cmd=1; simulate(40); CHECK(arm_diag.keil_stage==2 && !enabled && !moved);
#elif ARM_MASTER_ONLY
    CHECK(arm_diag.state==ARM_READY);
    button = 1; simulate(300);
    button = 0; simulate(300);
    CHECK(!enabled && !moved && arm_diag.master_presses==2);
    button = 1;
#else
    remote.rc.s[1] = RC_SW_DOWN;
    simulate(400);
    CHECK(arm_diag.state == ARM_READY && !enabled && !moved);
    remote.rc.s[1] = RC_SW_UP;
#endif
    simulate(720);
    CHECK(arm_diag.state == ARM_TRACK && enabled == ARM_JOINT_MASK && moved == ARM_JOINT_MASK);
    CHECK(g_dm_j3_diag.mailbox_count > 100);
    CHECK(fabsf(uint_to_float(g_dm_j3_diag.last_mailbox_pos_raw,-12.5f,12.5f,16)+2.37269f)<0.002f);
#if ARM_MASTER_ONLY
    CHECK(!arm_diag.gripper_on);
#if !ARM_USE_WAIST
    CHECK(!feedback[0].count && !feedback[4].count);
    CHECK(arm_diag.joint_mask==14 && enabled==14 && moved==14);
    CHECK(CAN_Send_Enqueue(&hcan1,1,enable,8)!=0);
    CHECK(CAN_Send_Enqueue(&hcan1,1,motion,8)!=0);
    CHECK(CAN_Send_Enqueue(&hcan1,5,enable,8)!=0);
    CHECK(CAN_Send_Enqueue(&hcan1,5,motion,8)!=0);
    angles[3]=-32000; simulate(100);
    CHECK(arm_diag.state==ARM_TRACK && enabled==14 && moved==14);
#endif
#else
    button = 1;
    simulate(60);
    CHECK(arm_diag.gripper_on && enabled == (ARM_JOINT_MASK|16) && moved == (ARM_JOINT_MASK|16));
#endif
    stopped = 0;
    hand_online = 0;
    simulate(90);
    CHECK(stopped == 31 && arm_diag.state == ARM_FAULT && arm_diag.reason == ARM_HAND_LOST);
    moved = enabled = 0;
    hand_online = 1;
    simulate(500);
    CHECK(!enabled && !moved && arm_diag.state == ARM_FAULT);
#if ARM_MASTER_ONLY
#if ARM_KEIL_ACTIVE
    arm_diag.keil_cmd=1; simulate(900);
#else
    button=0; simulate(300); button=1; simulate(300); button=0; simulate(500);
#endif
    CHECK(arm_diag.state==ARM_TRACK && moved==ARM_JOINT_MASK && enabled==ARM_JOINT_MASK);
    stopped=0;
#if ARM_KEIL_ACTIVE
    arm_diag.keil_cmd=0;
#else
    button=1;
#endif
    simulate(30);
    CHECK(!arm_diag.gripper_on && stopped==31 && moved==ARM_JOINT_MASK && enabled==ARM_JOINT_MASK);
    CHECK(arm_diag.state==ARM_LOCKED);
#endif
}

#if ARM_MASTER_ONLY && !ARM_USE_WAIST
static void three_axis_gate(void) {
    init_off();
    for (unsigned i=2; i<=4; ++i) receive(i,0);
    CAN_RxBuf_Process();
    CHECK(CAN_ArmClearOutputFault());
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    for (uint16_t i=1; i<=5; ++i) DMM_enable_motor_mode(i,MIT_MODE);
    drain();
    CHECK(enabled==14 && !moved);
    for (unsigned i=2; i<=4; ++i) receive(i,1);
    CAN_RxBuf_Process();
    for (uint16_t i=1; i<=5; ++i) DMM_mit_ctrl(i,0,0,0,0,0);
    drain();
    CHECK(moved==14 && !CAN_ArmOutputFault());
    moved=enabled=0;
    CAN_ArmSetOutput(CAN_ARM_WITH_GRIPPER);
    DMM_enable_motor_mode(1,MIT_MODE); DMM_enable_motor_mode(5,MIT_MODE);
    drain();
    CHECK(CAN_ArmOutputFault() && stopped==31 && !moved && !enabled);
}
#endif

static void pending_enable(void) {
    init_off();
    report(4, 0);
    receive(3, 1);  // New state is in the ISR queue, old snapshot still says disabled.
    CAN_ArmSetOutput(CAN_ARM_JOINTS);
    DMM_enable_motor_mode(3, MIT_MODE);
    drain();
    CHECK(CAN_ArmOutputFault() && !enabled && !moved);
}

static void control_stalled(void) {
    start(CAN_ARM_JOINTS);
    for (uint16_t i = 1; i <= 4; ++i) DMM_mit_ctrl(i, 0, 0, 0, 0, 0);
    drain();
    CHECK(moved==15);
    moved = 0;
    host_tick += 11;
    report(4, 1);
    drain();
    CHECK(CAN_ArmOutputFault()==6 && !moved && stopped==31);
}

static void bad_command(void) {
    start(CAN_ARM_JOINTS);
    DMM_mit_ctrl(256U+1U, 0, 0, 0, 0, 0);
    DMM_mit_ctrl(1, 13, 0, 0, 0, 0);
    DMM_mit_ctrl(2, 0, 0, -1, 0, 0);
    DMM_mit_ctrl(3, 0, 0, 0, 0, 30);
    drain();
    CHECK(!moved);
}

#if ARM_KEIL_ACTIVE
static void poll_feedback(void) {
    poll_only = hand_online = 1;
    arm_control_init();
    arm_init();
    remote.rc.s[0] = RC_SW_MID;
    remote.rc.s[1] = RC_SW_UP;
    simulate(1000);
    CHECK(arm_diag.state==ARM_READY);
    arm_diag.keil_cmd=1;
    simulate(1000);
    printf("poll only: state=%u reason=%u joint=%u enabled=%u\n",arm_diag.state,arm_diag.reason,arm_diag.joint,enabled);
    CHECK(arm_diag.state==ARM_TRACK && enabled==ARM_JOINT_MASK);
    stopped=0; dropped=3;
    simulate(100);
    CHECK(arm_diag.state==ARM_FAULT && stopped==31);
}
#endif
#define CASE(name) {#name, name}
static const struct { const char *name; void (*run)(void); } cases[] = {
    CASE(startup), CASE(rx_filter), CASE(rx_timing), CASE(rx_full), CASE(chassis_feedback), CASE(chassis_can_route),
#if ARM_MASTER_ONLY && !ARM_USE_WAIST
    CASE(three_axis_gate), CASE(full_cycle), CASE(poll_feedback)
#elif !ARM_MASTER_ONLY && ARM_USE_WAIST
    CASE(joints), CASE(stop), CASE(gate_switch), CASE(stale), CASE(motor_fault),
    CASE(lost_enable), CASE(blocked_queue), CASE(mailbox_reuse), CASE(tx_error), CASE(hal_error),
    CASE(add_gripper), CASE(missing_gripper), CASE(disable_retry),
    CASE(stop_during_enable), CASE(partial_enable), CASE(pending_enable),
    CASE(control_stalled), CASE(bad_command), CASE(full_cycle)
#else
    CASE(full_cycle)
#endif
};

int main(int argc, char **argv) {
    for (unsigned i = 0; i < sizeof(cases) / sizeof(*cases); ++i) {
        if (argc == 1) puts(cases[i].name);
        else if (!strcmp(argv[1], cases[i].name)) {
            bsp_can_init();
            cases[i].run();
            CHECK(!host_irq);
            return 0;
        }
    }
    return argc == 1 ? 0 : 2;
}
"""


def build(temp, *, legacy=False):
    sources = [Path(s) for s in SOURCES]
    for path in sources + [p.with_suffix(".h") for p in sources] + list(map(Path, HEADERS)):
        source = (ROOT / path).read_text(encoding="gbk")
        if path.name == "DJIMotor.c":
            # The unrelated legacy gimbal output is outside this CAN test.
            source = source.split("void CAN_cmd_j456(", 1)[0].rsplit("/**", 1)[0]
        (temp / path.name).write_text(source, encoding="utf-8")
    (temp / "stm32f4xx_hal.h").write_text(HAL, encoding="utf-8")
    for name in ("arm_control.c", "arm_control.h", "Arm_task.c", "Arm_task.h", "arm_safe.c", "arm_safe.h",
                 "arm_set_behaviour.c", "arm_set_behaviour.h", "remote_control.h",
                 "jiazhua_State.c", "jiazhua_State.h"):
        (temp / name).write_text((ROOT / "application" / name).read_text(encoding="gbk"), encoding="utf-8")
    for name in ("Cacl_CRC.c", "Calc_CRC.h"):
        (temp / name).write_text((ROOT / "bsp/boards" / name).read_text(encoding="gbk"), encoding="utf-8")
    (temp / "pid.h").write_text("")
    for name in ("main.h", "can.h", "cmsis_os.h", "dm_motor_ctrl.h"):
        (temp / name).write_text('#include "stm32f4xx_hal.h"\n')
    (temp / "host.c").write_text(TEST, encoding="utf-8")

    flags = "cl /nologo /std:c11 /utf-8 /W3 /WX /Fe:host.exe "
    if legacy:
        flags += "/DARM_MASTER_ONLY=0 /DARM_USE_WAIST=1 /DCHASSIS_USE_CAN1=1 "
    compile_cmd = flags + "host.c " + " ".join(p.name for p in sources)
    if not shutil.which("cl"):
        vs = Path(os.environ["ProgramFiles"]) / "Microsoft Visual Studio/2022/Community"
        vcvars = vs / "VC/Auxiliary/Build/vcvars64.bat"
        if not vcvars.is_file():
            raise SystemExit("Run in a Visual Studio x64 Native Tools Command Prompt.")
        compile_cmd = f'call "{vcvars}" >nul && ' + compile_cmd
    env = dict(os.environ, VSCMD_SKIP_SENDTELEMETRY="1")
    subprocess.run(compile_cmd, shell=True, cwd=temp, env=env, check=True, timeout=90)
    return temp / "host.exe"


def run_suite(legacy):
    with TemporaryDirectory(prefix="arm-can-") as directory:
        exe = build(Path(directory), legacy=legacy)
        cases = subprocess.check_output([exe], text=True, timeout=5).splitlines()
        failures = []
        for name in cases:
            result = subprocess.run([exe, name], timeout=5)
            if result.returncode:
                failures.append(name)
        if failures or not cases:
            raise SystemExit(f"FAILED {len(failures)}/{len(cases)}: {', '.join(failures)}")
        print(f"PASS {len(cases)} arm CAN host tests: {', '.join(cases)}")


if __name__ == "__main__":
    print("Current firmware configuration", flush=True)
    run_suite(False)
    print("Original 4-axis RC configuration with temporary CAN1 chassis routing", flush=True)
    run_suite(True)
