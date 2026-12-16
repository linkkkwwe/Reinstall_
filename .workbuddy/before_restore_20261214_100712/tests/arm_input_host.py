"""PC-only receiver regression tests. Run with python tests/arm_input_host.py.

Build the actual USART1, USART3, referee, and CRC sources in a temporary directory.
Use synthetic frames, stubbed interrupt flags, DMA registers, and millisecond ticks.
"""

import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
INPUTS = (
    "application/arm_control.c", "application/arm_control.h",
    "application/remote_control.c", "application/remote_control.h",
    "application/refree_judge.c", "application/refree_judge.h",
    "application/struct_typedef.h", "application/judge_task.h",
    "bsp/boards/Cacl_CRC.c", "bsp/boards/Calc_CRC.h", "bsp/boards/bsp_arm_refree.h",
)

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#undef errno
#define __packed
#define __attribute__(x)
#define RESET 0U
#define UART_FLAG_IDLE 0x10U
#define UART_FLAG_PE 0x01U
#define UART_FLAG_FE 0x02U
#define UART_FLAG_NE 0x04U
#define UART_FLAG_ORE 0x08U
#define UART_FLAG_RXNE 0x20U
#define DMA_SxCR_CT 0x80000U
#define UART_FLAG_TC 0x40U
#define USART_CR1_TCIE 0x40U
typedef struct { uint32_t SR, CR1; } uart_regs_t;
typedef struct { uint32_t BaudRate; } uart_init_t;
typedef struct { uart_regs_t *Instance; uart_init_t Init; } UART_HandleTypeDef;
typedef struct { uint32_t CR,NDTR; } dma_regs_t;
typedef struct { dma_regs_t *Instance; } DMA_HandleTypeDef;
static uart_regs_t u1,u3;
static dma_regs_t d1,d3;
UART_HandleTypeDef huart1 = {&u1,{115200}}, huart3 = {&u3,{100000}};
DMA_HandleTypeDef hdma_usart1_rx = {&d1}, hdma_usart3_rx = {&d3};
static uint32_t tick,mask,queued,tx_done;
static void HAL_UART_IRQHandler(UART_HandleTypeDef *h)
{
    assert(h==&huart1 && (h->Instance->CR1 & USART_CR1_TCIE));
    h->Instance->CR1 &= ~USART_CR1_TCIE;
    ++tx_done;
}
static uint32_t HAL_GetTick(void){return tick;}
static uint32_t __get_PRIMASK(void){return mask;}
static void __disable_irq(void){mask=1;}
static void __set_PRIMASK(uint32_t m){mask=m;}
#define __HAL_DMA_ENABLE(x) ((void)0)
#define __HAL_DMA_DISABLE(x) ((void)0)
#define __HAL_UART_CLEAR_IDLEFLAG(h) ((h)->Instance->SR=0)
#define RC_init(a,b,c) ((void)0)
#define RC_init_dbus(a,b,c) ((void)0)
#define pdFALSE 0
#define portYIELD_FROM_ISR(x) ((void)(x))
#define vTaskNotifyGiveFromISR(x,y) ((void)0)
#define xQueueCreate(x,y) ((void *)&queued)
#define xQueueSendFromISR(q,p,w) (queued++)
typedef void *QueueHandle_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
TaskHandle_t xJudgeTaskHandle;
uint16_t jbus_rx_len;

#pragma pack(push,1)
#include "Cacl_CRC.c"
#include "arm_control.c"
#include "remote_control.c"
#include "refree_judge.c"
#pragma pack(pop)

static void send1(const uint8_t *bytes,unsigned n,uint32_t flags)
{
    assert(n < SBUS_RX_BUF_NUM);
    memcpy(sbus_rx_buf[(d1.CR & DMA_SxCR_CT) != 0],bytes,n);
    d1.NDTR = SBUS_RX_BUF_NUM-n;
    u1.SR = UART_FLAG_IDLE|flags;
    USART1_IRQHandler();
}
static void send3(const uint8_t *bytes,unsigned n,uint32_t flags)
{
    assert(n < DBUS_RX_BUF_NUM);
    memcpy(dbus_rx_buf[(d3.CR & DMA_SxCR_CT) != 0],bytes,n);
    d3.NDTR = DBUS_RX_BUF_NUM-n;
    u3.SR = UART_FLAG_IDLE|flags;
    USART3_IRQHandler();
}
static void fix_crc(uint8_t *f)
{
    Append_CRC8_Check_Sum(f,5);
    Append_CRC16_Check_Sum(f,39);
}
static void make_master(uint8_t *f,uint8_t seq)
{
    const uint8_t hdr[]={0xa5,30,0,0,0,2,3,0x80,0,0xff,0xff,0x7f,0xff,0,0,0,1};
    memset(f,0,39);
    memcpy(f,hdr,sizeof(hdr));
    f[3]=seq;
    fix_crc(f);
}
static void make_rc(uint8_t *f,uint16_t a,uint16_t b,uint16_t c,uint16_t d,uint8_t left,uint8_t right)
{
    uint64_t x = (uint64_t)a|((uint64_t)b<<11)|((uint64_t)c<<22)|((uint64_t)d<<33)
        |((uint64_t)left<<46)|((uint64_t)right<<44);
    memset(f,0,18);
    memcpy(f,&x,6);
    f[12]=1;
    f[15]=0x80;
    f[17]=4;
}
static void test_arm(void)
{
    uint8_t f[80],v[80];
    arm_snapshot_t x,y;
    mask=1;
    arm_control_init();
    assert(mask==1 && !arm_get_snapshot(NULL));
    assert(!arm_ctrl_is_online() && mask==1 && !arm_get_snapshot(&x));
    assert(x.count==0 && x.epoch==0 && x.streak==0);
    mask=0;
    tick=50;
    make_master(f,254);
    arm_frame_parse(NULL,39);
    for (unsigned n=0;n<39;n++) send1(f,n,0);
    memcpy(f+39,f,39);
    send1(f,78,0);
    send1(f,40,0);
    for (uint32_t bit = 1; bit <= UART_FLAG_ORE; bit*=2) send1(f,39,bit);
    send1(f,39,UART_FLAG_RXNE);
    assert(!arm_ctrl_is_online() && queued==0);

    for(unsigned i=0;i<39;i++) {
        memcpy(v,f,39);
        v[i]^=1;
        arm_frame_parse(v,39);
        assert(!arm_ctrl_is_online());
    }
    unsigned invalid[]={0,1,2,4,5,6,15,16,17,36};
    for (unsigned i=0;i<sizeof(invalid)/sizeof(*invalid);i++){
        memcpy(v,f,39);
        v[invalid[i]]^=2;
        if(invalid[i]==4) Append_CRC16_Check_Sum(v,39);
        else fix_crc(v);
        arm_frame_parse(v,39);
        assert(!arm_ctrl_is_online());
    }
    assert(g_arm_format_errors==4);
    huart1.Init.BaudRate=921600;
    send1(f,39,0);
    assert(!arm_ctrl_is_online());
    huart1.Init.BaudRate=115200;
    judge_parse_frame(NULL,0);
    judge_parse_frame(f,5);
    judge_parse_frame(f,39);
    memcpy(jbus_rx_buffer,f,39);
    jbus_rx_len=39;
    judge_update();
    assert(jbus_rx_len==0 && !arm_ctrl_is_online() && !rc_is_online());
    send1(f,39,0);
    assert(arm_get_snapshot(&x) && mask==0);
    assert(x.raw[0]==-32768 && x.raw[1]==-1 && x.raw[2]==32767 && x.raw[3]==0);
    assert(x.seq==254 && x.key==1 && x.rx_ms==50 && x.count==1 && x.epoch==1 && x.streak==1);
    assert(!rc_is_online());
    tick+=20;
    f[7]=0;
    fix_crc(f);
    send1(f,39,0);
    assert(arm_get_snapshot(&y) && memcmp(&x,&y,sizeof(x))==0);
    judge_parse_frame(f,39);
    assert(get_arm_control_point()->joint_data.joint1_ecd==0x8000U);
    for(unsigned i=0;i<260;i++){
        tick+=20;
        make_master(f,(uint8_t)(255+i));
        send1(f,39,0);
        assert(arm_get_snapshot(&y));
        assert(y.epoch==1 && y.streak==(i+2>255?255:i+2) && y.count==i+2);
    }
    make_master(f,88);
    tick+=20;
    send1(f,39,0);
    assert(arm_get_snapshot(&x) && x.epoch==2 && x.streak==1);
    make_master(f,0);
    tick+=20;
    send1(f,39,0);
    assert(arm_get_snapshot(&x) && x.epoch==3 && x.seq==0 && x.streak==1);
    tick+=79;
    assert(arm_ctrl_is_online());
    tick++;
    send1(f,39,0);
    assert(!arm_get_snapshot(&y) && y.streak==0 && x.count==y.count && x.rx_ms==y.rx_ms);
    make_master(f,1);
    send1(f,39,0);
    assert(arm_get_snapshot(&x) && x.streak==1 && x.epoch==4 && x.count==y.count+1);
    tick+=80;
    for(unsigned i=2;i<8;i++){
        make_master(f,(uint8_t)i);
        send1(f,39,0);
        tick+=20;
    }
    assert(arm_get_snapshot(&y) && y.streak==6 && y.epoch==5);
    tick=UINT32_MAX-5;
    make_master(f,8);
    send1(f,39,0);
    tick+=79;
    assert(arm_ctrl_is_online());
    tick++;
    assert(!arm_ctrl_is_online());
    puts("PASS arm frame validation, signed payload, CRC, replay, wrap, epoch, timeout, isolation");
}
static void test_sample(void)
{
    // Independent vector, reflected CRC8 0x8C and CRC16 0x8408, all-ones seeds.
    uint8_t f[39]={0xa5,0x1e,0,7,0xfe,2,3,0xf0,0,0,0,8,0,0xff,0x81};
    f[37]=0x69; f[38]=0x77;
    arm_control_init();
    arm_snapshot_t s;
    send1(f,39,0);
    assert(arm_get_snapshot(&s) && s.raw[0]==-4096 && s.raw[1]==0 && s.raw[2]==2048 && s.raw[3]==-127 && s.key==0);
    puts("PASS independent 39-byte test vector");
}
static void test_rc(void)
{
    uint8_t f[40]={0},vf[21]={0xa9,0x53};
    uint32_t last;
    RC_ctrl_t x,y;
    remote_control_init();
    send3(f,18,0);
    assert(!rc_is_online() && !rc_get_snapshot(NULL,&last));
    tick=1000;
    make_rc(f,364,1024,1684,1023,3,2);
    send3(f,17,0);
    send3(f,19,0);
    for(uint32_t bit=1;bit<=8;bit*=2) send3(f,18,bit);
    send3(f,18,UART_FLAG_RXNE);
    assert(!rc_is_online());
    send3(f,18,0);
    mask=1;
    assert(rc_get_snapshot(&x,&last) && last==tick && mask==1);
    mask=0;
    assert(x.rc.ch[0]==-660 && x.rc.ch[1]==0 && x.rc.ch[2]==660 && x.rc.ch[3]==-1 && x.rc.s[0]==3 && x.rc.s[1]==2);
    assert(x.mouse.press_l==1 && x.key.v==0x8000);
    tick+=99;
    make_rc(f,363,1024,1024,1024,1,1); send3(f,18,0);
    make_rc(f,1024,1685,1024,1024,1,1); send3(f,18,0);
    make_rc(f,1024,1024,0,1024,1,1); send3(f,18,0);
    make_rc(f,1024,1024,1024,2047,1,1); send3(f,18,0);
    make_rc(f,1024,1024,1024,1024,0,1); send3(f,18,0);
    make_rc(f,1024,1024,1024,1024,1,0); send3(f,18,0);
    make_rc(f,1024,1024,1024,1024,1,1); f[12]=2;send3(f,18,0);
    f[12]=0; f[13]=255;send3(f,18,0);
    assert(rc_get_snapshot(&y,&last) && last==1000 && !memcmp(&x,&y,sizeof(x)));
    tick++;
    assert(!rc_get_snapshot(&y,&last) && last==1000 && y.rc.s[0]==0 && y.rc.ch[0]==0 && !y.key.v);
    make_rc(f,1024,1024,1024,1024,1,2);
    memcpy(vf+2,f,6);
    Append_CRC16_Check_Sum(vf,sizeof(vf));
    send1(vf,sizeof(vf),0);
    assert(!rc_is_online());
    huart1.Init.BaudRate=921600;
    vf[20]^=1;
    send1(vf,sizeof(vf),0);
    assert(!rc_is_online());
    vf[20]^=1;
    send1(vf,sizeof(vf),0);
    assert(rc_get_snapshot(&y,&last) && y.rc.s[0]==2 && y.rc.s[1]==0);
    tick=UINT32_MAX-8;
    send3(f,18,0);
    tick+=99;
    assert(rc_is_online());
    tick++;
    assert(!rc_is_online() && !mask);
    puts("PASS DBUS channels, switches, mouse, IRQ flags, atomic heartbeat, wrap, VT03 isolation");
}
int main(void)
{
    remote_control_init();
    u1.SR=UART_FLAG_TC; u1.CR1=USART_CR1_TCIE;
    USART1_IRQHandler();
    USART1_IRQHandler();
    assert(tx_done==1 && !arm_ctrl_is_online() && !rc_is_online());
    puts("PASS USART1 TX completion does not refresh input");
    test_arm();
    test_sample();
    test_rc();
    return 0;
}
"""


def build(temp):
    for path in INPUTS:
        source = ROOT / path
        (temp / source.name).write_text(source.read_text(encoding="gbk"), encoding="utf-8")
    for name in ("main.h", "bsp_rc.h", "task.h", "queue.h", "FreeRTOS.h", "usart.h"):
        (temp / name).write_text("/* supplied by test_input.c */\n")
    (temp / "test_input.c").write_text(HARNESS, encoding="utf-8")

    flags = "cl /nologo /std:c11 /utf-8 /O2 /W3 /WX /Fe:test_input.exe test_input.c"
    if not shutil.which("cl"):
        vswhere = Path(os.environ["ProgramFiles(x86)"]) / "Microsoft Visual Studio/Installer/vswhere.exe"
        if not vswhere.is_file():
            raise SystemExit("Run in a Visual Studio x64 Native Tools Command Prompt.")
        found = subprocess.check_output(
            [vswhere, "-latest", "-products", "*", "-utf8", "-find", "VC/Auxiliary/Build/vcvars64.bat"],
            encoding="utf-8", timeout=10,
        ).strip()
        if not Path(found).is_file():
            raise SystemExit("Install Visual Studio C++ Build Tools.")
        flags = f'call "{found}" >nul && ' + flags
    env = dict(os.environ, VSCMD_SKIP_SENDTELEMETRY="1")
    subprocess.run(flags, shell=True, cwd=temp, env=env, timeout=90, check=True)
    return temp / "test_input.exe"


def main():
    with TemporaryDirectory(prefix="arm-input-") as temp:
        exe = build(Path(temp))
        subprocess.run([exe], cwd=temp, timeout=10, check=True)


if __name__ == "__main__":
    main()
