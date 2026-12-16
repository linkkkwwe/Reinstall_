from pathlib import Path
import subprocess,tempfile,re
def source(name,a=1,b=None):
 s='\n'.join(Path('application/'+name).read_text('gbk').splitlines()[a-1:b])
 return re.sub(r'^\s*#include[^\n]*','',s,flags=re.M)+'\n'
s=r'''
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <assert.h>
#define PI 3.141592653589793f
#define __packed
#define MIT_MODE 0
typedef float fp32;
typedef int bool_t;
typedef int RC_ctrl_t;
static RC_ctrl_t rc;
static int ok=0;
static uint32_t ms;
static unsigned starts, sent;
static float pos[6],kp[6];
struct {int count;} can1_tx_buf;
struct {int latched_fault;} g_dm_j3_diag;
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x) (void)x
#define pdMS_TO_TICKS(t) (t)
#define vTaskDelay(x) (void)x
#define CAN_RingBuf_Clear(b) ((b)->count=0)
#define read_motor_ctrl_fbdata(i) (void)(i)
#define HAL_GetTick() ms
#define get_remote_control_point() (&rc)
'''
s+=source('arm_control.h')+source('DMMotor.h',54,78)+source('arm_set_behaviour.h',61,163)+source('Arm_task.h')
s+=r'''
volatile uint32_t arm_link_epoch;
volatile uint8_t arm_good_frames;
uint8_t arm_ctrl_is_online(void){return ok;}
ARM_ctrl_t input;
const ARM_ctrl_t *get_arm_control_point(void){return &input;}
DMMotor_measure_t fb[6];
#define get_DM_joint1_motor_measure_point() (&fb[1])
#define get_DM_joint2_motor_measure_point() (&fb[2])
#define get_DM_joint3_motor_measure_point() (&fb[3])
#define get_DM_joint4_motor_measure_point() (&fb[4])
#define get_DM_jiazhuan_motor_measure_point() (&fb[5])
arm_behaviour_e arm_behaviour=ARM_CUSTOM_ANGLE;
void Arm_behaviour_control_set(float*a,float*b,float*c,float*d,arm_control_t*e){}
void DMM_disable_motor_mode(int i,int mode){fb[i].err=0;}
void DMM_enable_motor_mode(int i,int mode){assert(i>=2&&i<=4);starts++;fb[i].err=1;}
void DMM_mit_ctrl(int i,float p,float v,float k,float kd,float t){
 assert(i>=2&&i<=4&&fb[i].err==1&&v==0&&t==0);
 if(sent<3)assert(k==0&&kd==0&&fabsf(fb[i].pos-p)<0.000001f);
 else assert(fabsf(pos[i]-p)<=ARM_STEP_RAD+0.000002f);
 sent++;pos[i]=p;kp[i]=k;
}
'''
s+=source('arm_set_behaviour.c',29,72).replace('Arm_behaviour_set(arm_set_mode);','')+source('Arm_task.c')
s+=r'''
void tick(int n,int follow){
 while(n--){
 ms+=2;
 for(int i=2;i<=4;i++)fb[i].rx_ms=ms;
 arm_cycle();
 if(follow&&tracking)for(int i=2;i<=4;i++)fb[i].pos=pos[i];
 }
}
int main(void){
 for(int i=2;i<=4;i++)fb[i].id=i;
 fb[2].pos=JOINT2_ZERO_RAD;fb[3].pos=JOINT3_ZERO_RAD;fb[4].pos=JOINT4_ZERO_RAD;
 arm_offset_init(&arm_control);arm_init(&arm_control);arm_off();
 arm_enable=1;tick(1500,0);assert(!starts&&!sent&&!arm_enable);
 assert(!arm_ready_diag.ready && arm_ready_diag.cause==STOP_HAND);
 ok=1;arm_good_frames=3;tick(500,0);assert(!arm_ready&&!starts);
 assert(arm_ready_diag.joint==4 && arm_ready_diag.cause==STOP_ALIGNMENT && arm_ready_diag.gap[2]<-3);
 input.joint_data.joint3_ecd=2350;tick(300,0);assert(arm_ready&&!starts);
 assert(arm_ready_diag.ready && !arm_ready_diag.cause);
 can1_tx_buf.count=10;tick(1,0);assert(!arm_ready_diag.ready && arm_ready_diag.cause==STOP_QUEUE);
 can1_tx_buf.count=0;fb[3].id=0;tick(1,0);assert(arm_ready_diag.joint==3 && arm_ready_diag.cause==STOP_CAN_ID);
 fb[3].id=3;tick(1,0);assert(arm_ready_diag.ready && !arm_ready_diag.cause);
 puts("PASS ready diagnostics: link, J4 offset, queue, J3 ID, ready");
 arm_enable=1;tick(2,0);assert(starts==3&&sent==3&&tracking);
 tick(20,0);assert(kp[2]>0&&kp[2]<2&&pos[2]==JOINT2_ZERO_RAD&&pos[3]==JOINT3_ZERO_RAD);
 input.joint_data.joint2_ecd=-100;input.joint_data.joint1_ecd=-100;input.joint_data.joint3_ecd=2450;
 tick(900,1);assert(tracking&&pos[2]<JOINT2_ZERO_RAD-0.15f&&pos[3]<JOINT3_ZERO_RAD-0.15f&&pos[4]>JOINT4_ZERO_RAD+0.15f);
 input.joint_data.joint2_ecd=-4000;input.joint_data.joint1_ecd=-4000;
 tick(30000,1);assert(tracking&&fabsf(pos[2]-(JOINT2_ZERO_RAD-3.49015f))<1e-5f&&fabsf(pos[3]-(JOINT3_ZERO_RAD-4.55675f))<1e-5f);
 input.joint_data.joint2_ecd=0;input.joint_data.joint1_ecd=0;
 tick(30000,1);assert(tracking&&fabsf(pos[2]-(JOINT2_ZERO_RAD-0.05f))<1e-5f&&fabsf(pos[3]-(JOINT3_ZERO_RAD-0.05f))<1e-5f);
 arm_link_epoch++;tick(1,0);assert(!enabled&&!arm_enable);
 tick(500,0);assert(starts==3&&!enabled);
 for(int scenario=0;scenario<6;scenario++){
   input.joint_data.joint2_ecd=0;input.joint_data.joint1_ecd=0;input.joint_data.joint3_ecd=2350;
   fb[2].pos=JOINT2_ZERO_RAD;fb[3].pos=JOINT3_ZERO_RAD;fb[4].pos=JOINT4_ZERO_RAD;
   fb[3].T_Rotor=0;fb[3].tor=0; ok=1;sent=0;
   tick(2,0);assert(arm_ready);arm_enable=1;tick(2,0);assert(tracking);
   switch(scenario){
   case 0: fb[3].T_Rotor=55;tick(1,0);break;
   case 1: fb[3].tor=-0.6f;tick(92,0);break;
   case 2: fb[3].rx_ms=ms-60;ms+=2;arm_cycle();break;
   case 3: arm_enable=0;tick(1,0);break;
   case 4: ok=0;tick(1,0);break;
   case 5: input.joint_data.joint1_ecd=-150;tick(220,0);break;
   }
   assert(!tracking&&!enabled&&!arm_enable);
   arm_stop_cause_t causes[]={STOP_TEMP,STOP_LOAD,STOP_CAN_TIMEOUT,STOP_COMMAND,STOP_HAND,STOP_NO_MOTION};
   assert(arm_last_stop.cause==causes[scenario]);
   if(scenario==5)printf("J%u stop after %u ms, set %.5f actual %.5f\n",arm_last_stop.joint,arm_last_stop.since_enable_ms,arm_last_stop.target,arm_last_stop.actual);
   tick(30,0); assert(arm_last_stop.cause==causes[scenario]);
 }
 puts("PASS temperature, torque stall, stale feedback, off, hand loss, frozen J3");
 puts("PASS idle, alignment, fresh enable, zero gain, ramp, signed axes, soft limits, reconnect");
}
'''
with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
 p=Path(td);(p/'test.c').write_text(s,'utf8')
 (p/'build.cmd').write_text('@call "C:\\Program Files\\Microsoft Visual Studio\\2022\\Community\\VC\\Auxiliary\\Build\\vcvars64.bat" >nul\ncl /nologo /utf-8 /std:c11 test.c && test.exe\n')
 subprocess.run(['cmd','/c','build.cmd'],cwd=td,check=True)

