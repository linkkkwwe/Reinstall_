"""Compile the firmware jog path against a fake debugger and CAN bus."""
import os
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
PRELUDE = r"""
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
#define ARM_KEIL_ACTIVE 1
#define ARM_ENABLING 2
#define ARM_HOLD 3
#define ARM_TRACK 4
#define HAL_OK 0
#define CAN_ESR_BOFF 4U
#define CAN_ESR_EPVF 2U
#define CoreDebug_DHCSR_C_DEBUGEN_Msk 1U
typedef int RC_ctrl_t;
typedef struct { uint32_t ESR; } regs_t;
typedef struct { regs_t *Instance; } CAN_HandleTypeDef;
static regs_t regs;
CAN_HandleTypeDef hcan1 = {&regs}, hcan2 = {&regs};
#define CHASSIS_CAN hcan1
static struct { uint32_t DHCSR; } debug_regs;
#define CoreDebug (&debug_regs)
static struct { uint32_t keil_cmd; uint8_t state; } arm_diag;
static int16_t sent[4], rpm;
static uint8_t temp, fresh, pending, tx_success;
static unsigned sent_count, aborts;
static uint32_t now;
static uint8_t CAN_ChassisJogPending(uint32_t mailbox)
{
    assert(mailbox==0 || mailbox==1);
    return mailbox && pending;
}
static uint8_t CAN_CancelChassisJog(uint32_t mailbox)
{
    if (!CAN_ChassisJogPending(mailbox)) return 1;
    pending=0;
    ++aborts;
    return 1;
}
static void CAN_cmd_chassis(int16_t a, int16_t b, int16_t c, int16_t d)
{
    assert(!a && !b && !c && !d);
    memset(sent,0,sizeof(sent));
}
static uint8_t CAN_TryChassisCurrent(const int16_t current[4], uint32_t *mailbox)
{
    assert(!pending);
    if (!tx_success) return 0;
    memcpy(sent,current,sizeof(sent));
    ++sent_count;
    pending=1;
    *mailbox=1U;
    return 1;
}
static uint8_t CAN_ChassisGetFeedback(uint8_t wheel, int16_t *out_rpm,
                                      uint8_t *out_temp, uint32_t max_age)
{
    assert(wheel<4 && max_age==30);
    *out_rpm=rpm;
    *out_temp=temp;
    return fresh;
}
"""
CASES = r"""
static void reset(void)
{
    (void)chassis_rc;
    now=1000; debug_regs.DHCSR=1; arm_diag.state=arm_diag.keil_cmd=regs.ESR=0;
    fresh=tx_success=1; rpm=0; temp=20; pending=0; sent_count=aborts=0;
    chassis_jog_mailbox=0;
    chassis_jog.cmd=chassis_jog.active_cmd=0;
    chassis_jog_poll(now);
}
static void finish(chassis_jog_result_e reason)
{
    assert(chassis_jog.result==reason && !chassis_jog.cmd &&
           !chassis_jog.active_cmd && !chassis_jog.left_ms);
    for (unsigned i=0;i<4;i++) assert(!sent[i]);
    unsigned before=sent_count;
    chassis_jog_poll(now+1);
    assert(sent_count==before);
}
int main(void)
{
    for (int command=-4;command<=4;command++) {
        if (!command) continue;
        reset();
        chassis_jog.cmd=command;
        chassis_jog_poll(now);
        assert(chassis_jog.active_cmd==command && chassis_jog.left_ms==200);
        for (int wheel=1;wheel<=4;wheel++) {
            int expected=0;
            if (command==wheel) expected=400;
            if (command==-wheel) expected=-400;
            assert(sent[wheel-1]==expected);
        }
        chassis_jog_poll(now+200);
        finish(CHASSIS_JOG_CAN_ERROR);
        assert(aborts==1);
    }
    reset(); chassis_jog.cmd=-4; chassis_jog_poll(now);
    pending=0; chassis_jog_poll(now+200); finish(CHASSIS_JOG_DONE);
    reset(); chassis_jog.cmd=1; chassis_jog_poll(now);
    chassis_jog.cmd=-1; chassis_jog_poll(now+1); finish(CHASSIS_JOG_CANCELLED);
    reset(); chassis_jog.cmd=4; chassis_jog_poll(now);
    rpm=601; pending=0; chassis_jog_poll(now+1); finish(CHASSIS_JOG_SPEED);
    reset(); chassis_jog.cmd=3; chassis_jog_poll(now);
    fresh=0; pending=0; chassis_jog_poll(now+1); finish(CHASSIS_JOG_FEEDBACK);
    reset(); chassis_jog.cmd=2; chassis_jog_poll(now);
    chassis_jog_stop(CHASSIS_JOG_RC_ONLINE); finish(CHASSIS_JOG_RC_ONLINE);
    reset(); chassis_jog.cmd=1; fresh=0; chassis_jog_poll(now); finish(CHASSIS_JOG_FEEDBACK); assert(!sent_count);
    reset(); chassis_jog.cmd=1; temp=55; chassis_jog_poll(now); finish(CHASSIS_JOG_TEMP); assert(!sent_count);
    reset(); chassis_jog.cmd=1; arm_diag.keil_cmd=1; chassis_jog_poll(now); finish(CHASSIS_JOG_ARM_BUSY); assert(!sent_count);
    reset(); chassis_jog.cmd=1; debug_regs.DHCSR=0; chassis_jog_poll(now); finish(CHASSIS_JOG_DEBUG_OFF); assert(!sent_count);
    reset(); chassis_jog.cmd=1; tx_success=0; chassis_jog_poll(now); finish(CHASSIS_JOG_CAN_ERROR); assert(!sent_count);
    reset(); chassis_jog.cmd=INT32_MIN; chassis_jog_poll(now); finish(CHASSIS_JOG_BAD_CMD); assert(!sent_count);
    puts("PASS jog selection and direction, timeout, RC stop, feedback, temperature, speed, and CAN failure");
}
"""

if __name__ == "__main__":
    firmware = (ROOT / "application/chassic_task.c").read_text(encoding="gbk")
    jog = firmware[firmware.index("#define CHASSIS_JOG_MS"):firmware.index("void chassis_rc_to_control_vector")]
    with TemporaryDirectory(prefix="chassis-jog-", ignore_cleanup_errors=True) as directory:
        tmp = Path(directory)
        (tmp / "test.c").write_text(PRELUDE + jog + CASES, encoding="utf8")
        if cc := shutil.which("gcc") or shutil.which("clang"):
            subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "test.c",
                            "-o", "test.exe"], cwd=tmp, check=True)
        else:
            command = "cl /nologo /std:c11 /utf-8 /W3 /WX test.c"
            if not shutil.which("cl"):
                vs = Path(os.environ["ProgramFiles"]) / "Microsoft Visual Studio/2022/Community"
                vcvars = vs / "VC/Auxiliary/Build/vcvars64.bat"
                command = f'call "{vcvars}" >nul && ' + command
            subprocess.run(command, shell=True, cwd=tmp, check=True, timeout=60)
        subprocess.run([str(tmp / "test.exe")], cwd=tmp, check=True, timeout=5)
