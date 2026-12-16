"""PC 回放。编译原工程的机械臂逻辑，用内存代替时钟、串口和电机，不操作开发板。"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import sys

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "application"


def source(name):
    # 沿用工程的结构体、参数、授权逻辑和整个控制周期。硬件依赖由下方桩提供。
    data = (APP / name).read_text(encoding="gbk")
    data = re.sub(r'^\s*#include[^\n]*', '', data, flags=re.M)
    return '\n#line 1 "' + name + '"\n' + data + '\n'


PRELUDE = r"""
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <float.h>
#include <stdlib.h>
#define __packed
#define PI 3.14159265358979323846f
typedef float fp32;
typedef uint8_t bool_t;
typedef int motor_measure_t;
"""

MOCK = r"""
#define CoreDebug_DHCSR_C_DEBUGEN_Msk 1U
static struct { uint32_t DHCSR; } debug_regs={1};
#define CoreDebug (&debug_regs)
#define CAN_ARM_OFF 0U
#define CAN_ARM_JOINTS 1U
#define CAN_ARM_WITH_GRIPPER 2U
#define pdMS_TO_TICKS(t) (t)
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s, t=%u, state=%u reason=%u J%u\n", \
    __LINE__, #x, clock_ms, arm_diag.state, arm_diag.reason, arm_diag.joint); exit(1); } } while(0)
static uint32_t clock_ms;
static RC_ctrl_t tx_rc;
static arm_snapshot_t tx_hand;
static ArmCanFeedback_t fb[5];
static uint8_t rc_ok, hand_ok, gate, tx_fault, missing, ack;
static unsigned enables[5], mit[5], stops;
static float cmd[5], last_kp[5];
static void vTaskDelay(uint32_t ms) { clock_ms += ms; }
static uint32_t HAL_GetTick(void) { return clock_ms; }
static void read_motor_ctrl_fbdata(uint16_t id) { CHECK(id>=1 && id<=5); }
const ARM_ctrl_t *get_arm_control_point(void) {return NULL;}
uint8_t rc_get_snapshot(RC_ctrl_t *out, uint32_t *ms) { *out=tx_rc; *ms=clock_ms; return rc_ok; }
uint8_t arm_get_snapshot(arm_snapshot_t *out) { *out=tx_hand; out->rx_ms=clock_ms; return hand_ok; }
void CAN_ArmReadFeedback(ArmCanFeedback_t out[5]) {memcpy(out,fb,sizeof(fb));}
static void CAN_ArmSetOutput(uint8_t g) {
    if (!g) {stops++; for(int i=0;i<5;i++) fb[i].motor.err=0;}
    gate=g;
}
static uint8_t CAN_ArmOutputFault(void) {return tx_fault;}
static uint8_t CAN_ArmClearOutputFault(void) {return !tx_fault;}
void DMM_disable_motor_mode(uint16_t id,uint16_t mode) {CHECK(mode==0);fb[id-1].motor.err=0;}
void DMM_enable_motor_mode(uint16_t id,uint16_t mode) {
    CHECK(mode==0 && gate && (id<5 || gate==2));
    enables[id-1]++;
    if (ack & (1U<<(id-1))) fb[id-1].motor.err=1;
}
void DMM_mit_ctrl(uint16_t id,float pos,float v,float kp,float kd,float tor) {
    int i=id-1;
    CHECK(gate && (id<5 || gate==2) && fb[i].motor.err==1);
    CHECK(tor==0 && v==0 && kp>=0 && kd>=0);
    if (!mit[i]) CHECK(fabsf(pos-fb[i].motor.pos)<0.00001f && kp==0.0f);
    else CHECK(fabsf(pos-cmd[i])<=ARM_TARGET_STEP+0.000002f);
    mit[i]++; cmd[i]=pos; last_kp[i]=kp;
}
"""

CASES = r"""
#line 1 "cases.c"
static void tick(int cycles)
{
    while (cycles--) {
        clock_ms+=2;
        for (int i=0;i<5;i++) {
            if (i+1==missing) continue;
            fb[i].count++;
            fb[i].arrival_ms=clock_ms;
        }
        arm_process();
    }
}
static void reset(void)
{
    clock_ms=10; debug_regs.DHCSR=1;
    memset(fb,0,sizeof(fb)); memset(&tx_rc,0,sizeof(tx_rc)); memset(&tx_hand,0,sizeof(tx_hand));
    memset(enables,0,sizeof(enables)); memset(mit,0,sizeof(mit)); arm_diag=(arm_diag_t){0};
    memset(last_hand,0,sizeof(last_hand));
    tx_fault=missing=0; rc_ok=hand_ok=1; ack=31;
    tx_rc.rc.s[0]=RC_SW_MID; tx_rc.rc.s[1]=RC_SW_DOWN;
    tx_hand.raw[0]=-910; tx_hand.raw[1]=-2180; tx_hand.raw[2]=2350 + 310; tx_hand.raw[3]=-100;
    tx_hand.epoch=1; tx_hand.streak=8;
    fp32 q[4];
    arm_snapshot_t zero_hand = tx_hand;
    zero_hand.raw[2] = 2350;
    get_arm_control_data(&zero_hand,q);
    CHECK(q[3]==0.0f);
    get_arm_control_data(&tx_hand,q);
    CHECK(q[1] < -PI && q[2] > 1.39f && q[2] < 1.40f && (ARM_USE_WAIST ? q[0]<0 : q[0]==0) && q[3]>0);
    for (int i=0;i<4;i++) fb[i].motor.pos=arm_param[i].offset+arm_param[i].dir*q[i];
    fb[4].motor.pos=-1.2f;
    arm_init();
}
#if ARM_MASTER_ONLY
static void press(int cycles)
{
    tx_hand.key ^= 1U;
    tick(cycles);
}
static void prepare(void)
{
    rc_ok=0; tick(165); CHECK(arm_diag.state==ARM_READY && !gate);
#if ARM_KEIL_ACTIVE
    CHECK(arm_diag.keil_stage==1 && !arm_diag.keil_cmd);
    arm_diag.keil_cmd=1; tick(10);
    CHECK(arm_diag.keil_stage==2 && !gate);
    tick(41);
    CHECK(arm_diag.state==ARM_ENABLING && arm_diag.keil_stage==3 && gate==1 && !mit[2]);
#else
    press(125); CHECK(arm_diag.master_presses==1 && !gate);
    press(125); CHECK(arm_diag.master_presses==2 && !gate);
    press(51); CHECK(arm_diag.state==ARM_ENABLING && gate==1 && !mit[2]);
#endif
}
#else
static void prepare(void)
{
    tick(165); CHECK(arm_diag.state==ARM_READY && gate==0);
    tx_rc.rc.s[1]=RC_SW_MID; tick(15);
    tx_rc.rc.s[1]=RC_SW_UP; tick(51);
    CHECK(arm_diag.state==ARM_ENABLING && gate==1 && !mit[2]);
}
#endif
static void start(void)
{
    reset(); prepare(); tick(1); CHECK(arm_diag.state==ARM_HOLD);
    tick(151); CHECK(arm_diag.state==ARM_TRACK && last_kp[2]==10 && !enables[4]);
}
static void fault(arm_reason_e code,int joint)
{
    CHECK(arm_diag.state==ARM_FAULT && !gate && arm_diag.reason==code && arm_diag.joint==joint);
    unsigned before=mit[2]; tick(100);
    CHECK(!gate && before==mit[2] && arm_diag.reason==code);
}
#if ARM_KEIL_ACTIVE
static void start_edge_test(void)
{
    reset();
    tx_hand.raw[1]=tx_hand.raw[0]=0;
    fb[1].motor.pos=arm_param[1].offset;
    fb[2].motor.pos=arm_param[2].offset;
    prepare();
    CHECK(arm_diag.edge_mask==6 && !mit[1] && !mit[2]);
    tick(155);
    CHECK(arm_diag.state==ARM_TRACK && !last_kp[1] && !last_kp[2] && last_kp[3]>0);
    CHECK(fabsf(cmd[1]-fb[1].motor.pos)<0.00001f);
    CHECK(fabsf(cmd[2]-fb[2].motor.pos)<0.00001f);
}
#endif

static void no_motion(void)
{
    CHECK(!gate);
    for(int i=0;i<5;i++) CHECK(!enables[i] && !mit[i]);
}
int main(void)
{
#if ARM_MASTER_ONLY
#if !ARM_USE_WAIST
    reset(); missing=1; tx_hand.raw[3]=1031; prepare(); tick(156);
    CHECK(arm_diag.state==ARM_TRACK && arm_diag.joint_mask==14);
    CHECK(!enables[0] && !mit[0] && !enables[4] && !mit[4]);
    CHECK(enables[1] && enables[2] && enables[3] && mit[1] && mit[2] && mit[3]);
    CHECK(motor[0]->arm_motor_mode==ARM_MOTOR_RAW && motor[1]->arm_motor_mode==ARM_MOTOR_CONTROL);
    tx_hand.raw[3]=-30000; tick(15);
    CHECK(arm_diag.state==ARM_TRACK && target[0]==0 && !mit[0]);
    for(int j=2;j<=4;j++) {
        reset(); rc_ok=0; missing=(uint8_t)j; tick(180); press(110); press(110); press(110);
        CHECK(arm_diag.reason==ARM_FEEDBACK_LOST && arm_diag.joint==j); no_motion();
        CHECK(arm_rx_loss.joint==(uint32_t)j && !arm_rx_loss.frames && arm_rx_loss.limit_ms==(ARM_KEIL_ACTIVE ? 120 : 80));
        start(); missing=(uint8_t)j; tick(25); CHECK(gate);
        tick(1); fault(ARM_FEEDBACK_LOST,j);
        CHECK(arm_rx_loss.joint==(uint32_t)j && arm_rx_loss.frames && arm_rx_loss.age_ms==52);
        CHECK(arm_rx_loss.limit_ms==50 && arm_rx_loss.state==ARM_TRACK);
        tick(50); CHECK(arm_rx_loss.age_ms==52);
    }
    puts("PASS J2/J3/J4 only, missing waist, ignored hand 4, each required feedback lost");
#else
    reset(); rc_ok=0; missing=1; tick(180); press(120); press(120); press(120); no_motion();
#endif
#if ARM_KEIL_ACTIVE
    // A delayed first J3 feedback must not trigger motion, even if the hand was online at boot.
    reset(); rc_ok=0; missing=3; tick(1200); no_motion();
    missing=0; tick(1400); no_motion(); CHECK(arm_diag.state==ARM_READY);
    reset(); rc_ok=0; fb[2].motor.pos=0; tick(2600); no_motion();
    CHECK(arm_diag.reason==ARM_ANGLE_LIMIT && arm_diag.joint==3);
    puts("PASS boot 5.2s: delayed J3 feedback or pos=0, no enable or MIT");

    // Hot plug with a valid but mismatched J2, then premature authorization and realignment.
    reset(); rc_ok=0; hand_ok=0; tick(2100); no_motion();
    tx_hand.raw[1]+=300; hand_ok=1; tx_hand.epoch++; tick(300);
    CHECK(arm_diag.reason==ARM_NOT_ALIGNED && arm_diag.joint==2);
    arm_diag.keil_cmd=1; tick(5); arm_diag.keil_cmd=2; tick(60); no_motion();
    tx_hand.raw[1]-=300; tick(400); no_motion();
    CHECK(arm_diag.keil_stage==1 && !arm_diag.keil_cmd);
    start();
    {
        fp32 old=cmd[1], other=cmd[2];
        tx_hand.raw[1]+=300; tx_hand.raw[0]-=10; tx_hand.count++;
        tick(10); CHECK(gate && cmd[1]==old && cmd[2]<other && run.hand_pending_mask==2);
        tx_hand.raw[1]-=300; tx_hand.count++; tick(10);
        CHECK(gate && cmd[1]==old && enables[1]==1);
        tx_hand.count++; tick(1); CHECK(cmd[1]==old && !run.hand_pending_mask);
        tx_hand.count=UINT32_MAX; tx_hand.raw[1]+=40; tick(10);
        CHECK(cmd[1]==old && run.hand_pending_mask==2);
        tx_hand.count++; tx_hand.raw[1]+=2; tick(1);
        CHECK(gate && !run.hand_pending_mask && cmd[1]>old && cmd[1]-old<0.00021f);
    }
    start(); tx_hand.raw[1]+=40; tick(1); tx_hand.epoch++; tick(1); fault(ARM_HAND_LOST,0);
    CHECK(!run.hand_pending_mask);
    puts("PASS no replay / spike rejection / new frame and count wrap / disconnect");

    // A continuous lead pauses J3 only. Do not chase a stored destination.
    start();
    for(int k=0;k<4;k++){ tx_hand.raw[0]-=25; tick(1); }
    CHECK(run.hand_hold_mask==4 && gate && arm_diag.state==ARM_TRACK);
    {
        fp32 j3=cmd[2], j2=cmd[1];
        tx_hand.raw[1]+=10; tick(25);
        CHECK(cmd[2]==j3 && cmd[1]>j2 && gate);
        for(int k=0;k<3;k++){ tx_hand.raw[0]+=25; tick(1); }
        CHECK(cmd[2]==j3 && run.hand_hold_mask==4);
        tx_hand.raw[0]+=15; tick(1);
        CHECK(!run.hand_hold_mask && cmd[2]<j3 && j3-cmd[2]<0.00021f && enables[2]==1);
    }
    start();
    for(int k=0;k<4;k++){ tx_hand.raw[0]-=25; tick(1); }
    missing=3; tick(26); fault(ARM_FEEDBACK_LOST,3);
    CHECK(!run.hand_hold_mask);
    puts("PASS independent lead hold / bounded resume / feedback loss while paused");

    // Frozen real joint, valid fresh feedback, no simulated torque alarm.
    start(); tx_hand.raw[0]-=25; tick(100);
    CHECK(arm_diag.state==ARM_TRACK && cmd[2]<fb[2].motor.pos-0.019f);
    tx_hand.raw[0]-=25; tick(150); fault(ARM_STALL,3);
    tick(2100); CHECK(!gate && enables[2]==1 && !arm_diag.keil_cmd);
    puts("PASS J3 frozen: rising target, stall stop, no automatic re-enable");

    reset(); rc_ok=0; arm_diag.keil_cmd=1; tick(300); no_motion(); CHECK(!arm_diag.keil_cmd);
    reset(); rc_ok=0; tick(200); arm_diag.keil_cmd=2; tick(200); no_motion(); CHECK(!arm_diag.keil_cmd);
    arm_diag.keil_stage=3; tick(200); no_motion();
    reset(); rc_ok=0; tick(200); arm_diag.keil_cmd=1; tick(5); hand_ok=0; tick(5);
    hand_ok=1; tick(200); no_motion(); CHECK(!arm_diag.keil_cmd);
    reset(); rc_ok=0; tick(200); arm_diag.keil_cmd=1; tick(5);
    arm_diag.keil_cmd=0; tick(100); no_motion();
    reset(); rc_ok=0; tick(200); press(150); press(150); press(300); no_motion();
    reset(); rc_ok=0; debug_regs.DHCSR=0; tick(200); arm_diag.keil_cmd=1; tick(150);
    no_motion(); CHECK(arm_diag.reason==ARM_KEIL_REQUIRED);
    reset(); prepare(); arm_diag.keil_cmd=0; tick(1); CHECK(!mit[2] && !gate);
    start(); arm_diag.keil_cmd=0; tick(1); CHECK(!gate && !arm_diag.left_ms);
    start(); debug_regs.DHCSR=0; tick(1); fault(ARM_KEIL_REQUIRED,0);
    start();
    float initial_pos=fb[2].motor.pos;
    for (int n=0;n<5;n++) {
        tx_hand.raw[0]-=18;
        for (int j=0;j<150;j++) {
            tick(1);
            CHECK(gate==1 && !arm_diag.edge_mask);
            fb[2].motor.pos=cmd[2];
        }
    }
    CHECK(fabsf(fb[2].motor.pos-initial_pos)>0.10f);
    tick(5000);
    CHECK(gate==1 && arm_diag.state==ARM_TRACK && !arm_diag.left_ms);
    arm_diag.keil_cmd=0; tick(1); CHECK(!gate && !arm_diag.keil_cmd);
    tick(500); CHECK(!gate && enables[2]==1);

    reset(); rc_ok=0; tick(165); missing=3; tick(60);
    CHECK(arm_diag.state==ARM_READY && !gate);
    tick(1); CHECK(arm_diag.reason==ARM_FEEDBACK_LOST && arm_rx_loss.age_ms==122);
    reset(); rc_ok=0; tick(165); missing=3; tick(41); arm_diag.keil_cmd=1; tick(1);
    CHECK(!gate && arm_diag.reason==ARM_FEEDBACK_LOST && arm_rx_loss.limit_ms==80);
    start(); missing=3; tick(20); tx_hand.raw[1]-=10;
    { fp32 old=cmd[1]; tick(5); CHECK(gate && cmd[1]==old);
      missing=0; tick(1); CHECK(gate && cmd[1]!=old); }
    start_edge_test();
    tick(5000);
    CHECK(gate && arm_diag.keil_cmd==1 && arm_diag.edge_mask==6 && !arm_diag.left_ms);
    CHECK(!last_kp[1] && !last_kp[2] && last_kp[3]>0);
    arm_diag.keil_cmd=0; tick(1); CHECK(!gate && !arm_diag.keil_cmd);
    tick(500); CHECK(!gate && enables[2]==1);
    start_edge_test(); tick(1600); missing=3; tick(26); fault(ARM_FEEDBACK_LOST,3);
    start_edge_test();
    tx_hand.raw[1]=16; tick(20); CHECK(gate && !last_kp[1]);
    tx_hand.raw[1]=17; tick(20); CHECK(gate && !last_kp[1] && arm_diag.reason==ARM_OK);
    CHECK(fabsf(cmd[1]-fb[1].motor.pos)<0.00001f);
    start_edge_test();
    tx_hand.raw[0]=16; tick(20);
    CHECK(gate && !last_kp[2] && fabsf(cmd[2]-fb[2].motor.pos)<0.00001f);
    tx_hand.raw[0]=17; tick(20); CHECK(gate && !last_kp[2] && arm_diag.reason==ARM_OK);
    tx_hand.raw[0]=37; tx_hand.raw[2]+=10; tick(10);
    CHECK(gate && !last_kp[2] && cmd[3]>fb[3].motor.pos);
    tx_hand.raw[0]=15; tick(1); tx_hand.raw[0]=0; tick(1);
    tx_hand.raw[0]=-15; tick(3);
    CHECK(gate && last_kp[2]>0 && cmd[2]<fb[2].motor.pos && enables[2]==1);
    start_edge_test();
    tx_hand.raw[0]=-15; tick(2); CHECK(last_kp[2]>0);
    { fp32 held=cmd[2]; tx_hand.raw[0]=4; tick(20);
      CHECK(gate && cmd[2]==held && arm_diag.reason==ARM_OK); }
    start_edge_test();
    fb[2].motor.pos+=0.008f; tick(1); fault(ARM_ANGLE_LIMIT,3);
    start_edge_test();
    tx_hand.raw[1]=-20; tx_hand.raw[0]=-20; tick(1);
    CHECK(!last_kp[1] && !last_kp[2]);
    tick(19);
    CHECK(last_kp[1]>0 && last_kp[1]<2 && last_kp[2]>0);
    CHECK(cmd[1]<fb[1].motor.pos && cmd[2]<fb[2].motor.pos);
    tick(140); CHECK(gate && last_kp[1]==10);
    tick(100); fault(ARM_STALL,2);
    start_edge_test(); tx_hand.raw[0]=-12; tick(260); fault(ARM_STALL,3);
    start_edge_test(); fb[2].motor.pos-=0.11f; tick(1); fault(ARM_KEIL_RANGE,3);
    start_edge_test(); tx_hand.raw[0]=-15; tick(5);
    hand_ok=0; tick(1); fault(ARM_HAND_LOST,0);
    start_edge_test();
    // J3 and J4 follow independently with J2 still at its stop.
    tx_hand.raw[2]+=10;
    tx_hand.raw[0]=-25;
    for(int n=0;n<500;n++) {
        if(n==100 || n==200) tx_hand.raw[0]-=20;
        float previous=cmd[2];
        tick(1);
        CHECK(gate && arm_diag.state==ARM_TRACK && !last_kp[1]);
        CHECK(fabsf(cmd[2]-previous)<0.000201f);
        CHECK(last_kp[2]<=10 && last_kp[3]>0);
        fb[2].motor.pos=cmd[2]; fb[3].motor.pos=cmd[3];
    }
    CHECK(arm_param[2].offset-cmd[2]>0.095f && arm_diag.edge_mask==2);
    CHECK(last_kp[2]==10 && enables[2]==1 && !arm_diag.left_ms);
    CHECK(cmd[3]>arm_param[3].offset + 0.48f);
    arm_diag.keil_cmd=0; tick(1); CHECK(!gate);
    // A large continuous lead can be brought back without reauthorizing.
    start_edge_test();
    for(int n=0;n<5;n++){ tx_hand.raw[0]-=20; tick(1); }
    CHECK(gate && run.hand_hold_mask==4);
    for(int n=0;n<5;n++){ tx_hand.raw[0]+=20; tick(1); }
    CHECK(gate && !run.hand_hold_mask);
    reset(); tx_hand.raw[0]=-32;
    fb[2].motor.pos=arm_param[2].offset-0.049f;
    prepare(); tick(155); CHECK(arm_diag.edge_mask==4);
    tx_hand.raw[0]=-43; tick(2);
    CHECK(gate && last_kp[2]>0 && cmd[2]<fb[2].motor.pos);
    start_edge_test(); tx_hand.raw[0]=-100; tick(10);
    CHECK(gate && !last_kp[2] && run.hand_pending_mask==4);
    tx_hand.count++; tick(1); CHECK(gate && !last_kp[2] && run.hand_hold_mask==4);
    start_edge_test();
    tick(2000); /* Wait beyond the former deadline before moving. */
    for (int n=0;n<350 && arm_diag.edge_mask;n++) {
        tx_hand.raw[1]=tx_hand.raw[0]=n<80 ? -20 : -41;
        tick(1);
        CHECK(gate);
        if (!arm_diag.edge_mask) break;
        CHECK(last_kp[1]<=10 && last_kp[2]<=10 && last_kp[3]>0);
        CHECK(cmd[1]<=fb[1].motor.pos && cmd[2]<=fb[2].motor.pos);
        fb[1].motor.pos=cmd[1]; fb[2].motor.pos=cmd[2];
    }
    CHECK(gate && arm_diag.keil_cmd==1 && !arm_diag.edge_mask && !arm_diag.left_ms);
    CHECK(arm_diag.reason==ARM_OK && arm_diag.state==ARM_TRACK);
    CHECK(last_kp[1]==10 && last_kp[2]==10 && last_kp[3]>0);
    CHECK(enables[1]==1 && enables[2]==1);
    tx_hand.raw[0]=tx_hand.raw[1]=-20; tick(1);
    tx_hand.raw[0]=tx_hand.raw[1]=0;
    for(int n=0;n<200;n++){
        tick(1); CHECK(gate);
        CHECK(motor[1]->relative_angle_set<=-0.04999f && motor[2]->relative_angle_set>=0.04999f);
    }
    tx_hand.raw[0]=14; tick(20);
    CHECK(gate && motor[2]->relative_angle_set>=0.04999f);
    fb[2].motor.pos=arm_param[2].offset; tick(1); fault(ARM_ANGLE_LIMIT,3);
    puts("PASS independent J2/J3/J4 / ramp / stall / inward only / soft limits");
    puts("PASS Keil command interlock / no early start / timeout / zero / disconnect bit / travel");
#endif
    reset(); rc_ok=0; tx_hand.key=1; tick(1500); no_motion();
    press(150); press(700); CHECK(!arm_diag.master_presses); no_motion();
    reset(); rc_ok=0; tick(180); press(15); press(15); press(15); tick(200); no_motion();
    reset(); rc_ok=0; tick(180); press(105); press(105); press(25); press(250); no_motion();
    reset(); rc_ok=0; tick(180); press(100); press(100); tx_hand.epoch++; tick(180);
    press(100); tick(100); no_motion();
    reset(); rc_ok=0; tick(180); press(100); press(100); hand_ok=0; tick(60);
    hand_ok=1; tx_hand.key^=1U; tick(200); no_motion();
    reset(); rc_ok=0; fb[2].motor.pos=0; tick(180); press(100); press(100); press(100);
    CHECK(arm_diag.reason==ARM_ANGLE_LIMIT && arm_diag.joint==3); no_motion();
    reset(); rc_ok=0; fb[1].motor.pos+=0.1f; tick(180); press(120); press(120); press(120);
    CHECK(arm_diag.reason==ARM_NOT_ALIGNED); no_motion();
    reset(); rc_ok=0; missing=4; tick(180); press(120); press(120); press(120); no_motion();
    reset(); rc_ok=0; tx_hand.key=1; prepare(); press(1); CHECK(!gate && !mit[2]);
    reset(); prepare(); tick(10); press(1); CHECK(!gate && !enables[4]);
    start(); press(1); CHECK(!gate && !enables[4]); tick(600); CHECK(!gate && enables[2]==1);
    start(); rc_ok=1; tx_rc.rc.s[1]=RC_SW_UP; tx_rc.key.v=KEY_PRESSED_OFFSET_F;
    tick(5); CHECK(gate==1 && !enables[4] && !mit[4]);
    tx_rc.key.v=KEY_PRESSED_OFFSET_B; tick(1); CHECK(!gate);
    puts("PASS PB12 handling / no RC / bounce / fourth click / fault / claw blocked");
#else
    reset(); tx_rc.rc.s[1]=RC_SW_UP; hand_ok=0; tick(2500); hand_ok=1; tick(2500); no_motion();
    reset(); rc_ok=0; tick(2500); no_motion();
    reset(); tx_rc.rc.ch[3]=150; tick(200); tx_rc.rc.s[1]=RC_SW_UP; tick(200); no_motion();
    reset(); tx_hand.streak=4; tick(200); tx_rc.rc.s[1]=RC_SW_UP; tick(200); no_motion();
    reset(); missing=4; tick(200); tx_rc.rc.s[1]=RC_SW_UP; tick(200); no_motion();
    reset(); fb[2].motor.pos=0.0f; tick(200); CHECK(arm_diag.reason==ARM_ANGLE_LIMIT); no_motion();
    reset(); fb[1].motor.pos+=0.1f; tick(200); CHECK(arm_diag.reason==ARM_NOT_ALIGNED); no_motion();
    reset(); tx_hand.raw[1]=0; tick(200); CHECK(arm_diag.reason==ARM_ANGLE_LIMIT); no_motion();
    reset(); tick(200); tx_rc.rc.s[1]=RC_SW_MID; tick(800); tx_rc.rc.s[1]=RC_SW_UP; tick(100); no_motion();
    reset(); tick(200); tx_rc.rc.s[1]=RC_SW_UP; tick(20); tx_rc.rc.s[1]=RC_SW_MID; tick(200); no_motion();
#endif
    puts("PASS boot / reconnect / consent / signed multi-turn / limits / missing J4");
    reset(); ack=27; prepare(); tick(55); fault(ARM_ENABLE_TIMEOUT,3); CHECK(!mit[0] && !mit[2]);
    reset(); ack=23; prepare(); tick(10); CHECK(!mit[2]); fb[3].motor.err=1; tick(1);
    CHECK(mit[2]==1 && last_kp[2]==0);
    reset(); prepare(); tx_hand.raw[1]+=20; tick(1); fault(ARM_NOT_ALIGNED,2);
    start(); float pos=cmd[2]; tx_hand.raw[0]-=20; tick(36);
#if ARM_KEIL_ACTIVE
    CHECK(pos-cmd[2]>0.0069f && pos-cmd[2]<0.0075f);
#else
    CHECK(pos-cmd[2]>0.030f && pos-cmd[2]<0.032f);
#endif
    hand_ok=0; tick(1); fault(ARM_HAND_LOST,0); hand_ok=1; tick(400); CHECK(!gate && enables[2]==1);
    tx_hand.raw[0]+=20; tx_rc.rc.s[1]=RC_SW_DOWN; tick(170);
#if ARM_MASTER_ONLY
    CHECK(arm_diag.state==ARM_FAULT && !gate && !arm_diag.master_presses);
#if ARM_KEIL_ACTIVE
    arm_diag.keil_cmd=1; tick(51);
#else
    press(125); press(125); press(51);
#endif
    CHECK(arm_diag.state==ARM_ENABLING && gate==1);
#else
    CHECK(arm_diag.state==ARM_READY && !gate);
#endif
    start(); tx_hand.epoch++; tick(1); fault(ARM_HAND_LOST,0);
#if ARM_KEIL_ACTIVE
    start(); tx_hand.raw[0]-=100; tick(1); tx_hand.count++; tick(10);
    CHECK(gate && run.hand_hold_mask==4 && cmd[2]==fb[2].motor.pos);
    missing=3; tick(26); fault(ARM_FEEDBACK_LOST,3);
#else
    start(); tx_hand.raw[0]-=100; tick(1); fault(ARM_HAND_JUMP,3);
#endif
#if !ARM_MASTER_ONLY
    start(); rc_ok=0; tick(1); fault(ARM_RC_LOST,0);
    start(); tx_rc.key.v=KEY_PRESSED_OFFSET_B; tick(1); CHECK(!gate && arm_diag.state==ARM_LOCKED);
    tx_rc.key.v=0; tick(200); CHECK(!gate);
#endif
    puts("PASS enable acknowledgment / first MIT / step / epoch / heartbeat / disarm");
    start(); missing=3; tick(26); fault(ARM_FEEDBACK_LOST,3);
    start(); fb[2].motor.err=0; tick(1); fault(ARM_MOTOR_ERROR,3);
    start(); fb[2].fault=12; tx_fault=1; tick(1); fault(ARM_MOTOR_ERROR,3);
    CHECK(arm_diag.motor_status==12 && arm_diag.can_fault==1);
    start(); fb[2].motor.T_Rotor=55; tick(1); fault(ARM_OVERHEAT,3);
    start(); fb[2].motor.pos=0; tick(1); fault(ARM_ANGLE_LIMIT,3);
    start(); fb[2].motor.pos=NAN; tick(1); fault(ARM_ANGLE_LIMIT,3);
    start(); fb[2].motor.vel=-1; tick(1); fault(ARM_OVERSPEED,3);
    start(); fb[1].motor.tor=3; tick(1); fault(ARM_OVERTORQUE,2);
    start(); fb[1].motor.pos-=0.1f; tick(1); fault(ARM_TRACK_ERROR,2);
    start(); fb[2].motor.tor=-0.6f; tick(92); fault(ARM_STALL,3);
    start(); tx_fault=1; tick(1); fault(ARM_CAN_ERROR,0);
    start(); clock_ms+=12; tick(1); fault(ARM_LOOP_TIMEOUT,0);
    reset(); clock_ms=0xffffff28U; arm_init(); prepare(); tick(155); CHECK(arm_diag.state==ARM_TRACK);
    puts("PASS motor faults / stall / queue / loop timeout / tick wrap");
#if !ARM_MASTER_ONLY
    reset(); tx_hand.key=1; prepare(); tick(160); CHECK(!enables[4] && !mit[4]);
    tx_hand.key=0; tick(3); CHECK(enables[4]==1 && mit[4]==2 && gate==2);
    tick(165); CHECK(cmd[4]>-1.2f);
    fb[4].motor.err=0; tick(1); fault(ARM_MOTOR_ERROR,5);
    start(); missing=5; tick(50); CHECK(gate==1);
    tx_rc.key.v=KEY_PRESSED_OFFSET_C; tick(1); fault(ARM_FEEDBACK_LOST,5); CHECK(!enables[4]);
    puts("PASS gripper edge / separate feedback / shared fault latch");
#endif
    return 0;
}
"""

def run_test(mode, waist, keil):
    headers = ("DMMotor.h", "remote_control.h", "arm_control.h", "arm_set_behaviour.h",
               "CAN_receive.h", "jiazhua_State.h", "Arm_task.h", "arm_safe.h")
    files = ("arm_set_behaviour.c", "jiazhua_State.c", "arm_safe.c", "Arm_task.c")
    data = f"#define ARM_KEIL_FOLLOW {keil}\n#define ARM_MASTER_ONLY {mode}\n#define ARM_USE_WAIST {waist}\n" + PRELUDE + "".join(map(source, headers)) + MOCK + "".join(map(source, files)) + CASES
    with tempfile.TemporaryDirectory(prefix="arm_cycle_", ignore_cleanup_errors=True) as tmp:
        Path(tmp, "test.c").write_text(data, encoding="utf-8")
        if cc := shutil.which("gcc") or shutil.which("clang"):
            subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "test.c",
                            "-lm", "-o", "test.exe"], cwd=tmp, check=True)
        else:
            vs = Path(r"C:\Program Files\Microsoft Visual Studio\2022\Community\VC")
            vc = vs / "Auxiliary/Build/vcvars64.bat"
            cmd = [f'call "{vc}" >nul || exit /b 1',
                   "cl /nologo /std:c11 /W3 /WX /utf-8 test.c || exit /b 1"]
            if "--tidy" in sys.argv:
                tidy = vs / "Tools/Llvm/x64/bin/clang-tidy.exe"
                cmd.append(f'"{tidy}" test.c -checks=-*,clang-analyzer-*,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling -- -std=c11')
            Path(tmp, "build.cmd").write_text("@echo off\n" + "\n".join(cmd) + "\n", encoding="ascii")
            subprocess.run(["cmd.exe", "/d", "/c", "build.cmd"], cwd=tmp, check=True)
        subprocess.run([str(Path(tmp, "test.exe"))], cwd=tmp, check=True)


if __name__ == "__main__":
    for mode, waist, keil in ((1,0,1), (1,0,0), (1,1,1), (0,1,1), (0,0,1)):
        print(f"ARM_MASTER_ONLY={mode} ARM_USE_WAIST={waist} ARM_KEIL_FOLLOW={keil}", flush=True)
        run_test(mode, waist, keil)
