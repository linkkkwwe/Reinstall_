$ErrorActionPreference = 'Stop'
$enc = [System.Text.Encoding]::GetEncoding(28591)  # Latin1: 1 byte <-> 1 char, ÎÞËðÍù·µ

function New-Patcher([string]$Path) {
    $script:C = [System.IO.File]::ReadAllText($Path, $enc)
    $script:N = if ($script:C.Contains("`r`n")) { "`r`n" } else { "`n" }
    $script:Path = $Path
    $script:Name = Split-Path $Path -Leaf
}
function Rep([string]$Old, [string]$New) {
    $Old = $Old.Replace('{NL}', $script:N)
    $New = $New.Replace('{NL}', $script:N)
    $n = ([regex]::Matches($script:C, [regex]::Escape($Old))).Count
    if ($n -ne 1) {
        Write-Host ("FAIL {0}: got {1} for <<{2}>>" -f $script:Name, $n, ($Old.Substring(0, [Math]::Min(70, $Old.Length))))
        exit 1
    }
    $script:C = $script:C.Replace($Old, $New)
}
function Save() {
    [System.IO.File]::WriteAllText($script:Path, $script:C, $enc)
    Write-Host ("OK   {0}" -f $script:Name)
}

# ================= reinstall_app.c =================
New-Patcher 'D:\mxproject\Reinstall\Application\reinstall_app.c'

Rep '#include "jiazhua_State.h"   /* jiazhua_step() */' '#include "jiazhua_State.h"   /* jiazhua_step() */{NL}#include "reinstall_tasks.h"'

Rep 'static bool arm_fault;{NL}static bool chassis_fault;{NL}static bool yaw_fault;{NL}static bool head_fault;{NL}static bool feed_fault;' 'static bool arm_fault;{NL}static bool chassis_fault;'

Rep 'volatile uint8_t g_reinstall_startup_failure;' 'volatile uint8_t g_reinstall_startup_failure;{NL}volatile uint32_t g_reinstall_fault_mask;'

Rep '    yaw_control_init();{NL}    head_control_init();{NL}    feed_control_init();{NL}    return true;{NL}}' '    yaw_control_init();{NL}    head_control_init();{NL}    feed_control_init();{NL}{NL}    /* create per-module FreeRTOS tasks (static stacks) */{NL}    if (!reinstall_tasks_create()){NL}    {{NL}        g_reinstall_startup_failure = 4U;{NL}        return false;{NL}    }}{NL}    return true;{NL}}'

Rep '    uint32_t wake_at;{NL}    uint32_t arm_last_tick = 0;{NL}    uint32_t jiazhua_last_tick = 0;{NL}    uint32_t last_1ms_tick = 0;' '    uint32_t wake_at;'

Rep '        if (REINSTALL_ARM_COMMISSIONED && (uint32_t)(now - arm_last_tick) >= 2U){NL}        {{NL}            arm_task_step();{NL}            arm_last_tick = now;{NL}        }}' '        /* arm runs in its own task (reinstall_tasks.c) */'

Rep '        if (REINSTALL_ARM_COMMISSIONED && (uint32_t)(now - jiazhua_last_tick) >= 10U){NL}        {{NL}            jiazhua_step();{NL}            jiazhua_last_tick = now;{NL}        }}' '        /* gripper runs in its own task (reinstall_tasks.c) */'

Rep '            yaw_fault = !yaw_control_step(now);' '            /* yaw runs in yaw_task */'

Rep '            head_fault = !head_control_step(now);' '            /* pitch+friction run in head_task */'

Rep '            feed_fault = !feed_control_step(now);' '            /* feed runs in feed_task */'

Rep '        g_reinstall_motion_fault = arm_fault || chassis_fault || yaw_fault || head_fault || feed_fault;' '        g_reinstall_motion_fault = arm_fault || chassis_fault || (g_reinstall_fault_mask != 0U);'

Rep '        Arm_behaviour_mode_set(&arm_control);' '        /* arm_control owned by arm_task; only arm_behaviour is written here */'

Save

# ================= freertos.c =================
New-Patcher 'D:\mxproject\Reinstall\Core\Src\freertos.c'
Rep '  .priority = (osPriority_t) osPriorityNormal,' '  .priority = (osPriority_t)((int)osPriorityRealtime - 1),'
Save

# ================= can_rx_service.c =================
New-Patcher 'D:\mxproject\Reinstall\Services\CAN\can_rx_service.c'
Rep '        .priority = osPriorityHigh' '        .priority = osPriorityRealtime'
Save

# ================= uvprojx =================
New-Patcher 'D:\mxproject\Reinstall\MDK-ARM\Reinstall.uvprojx'
Rep '            <File>{NL}              <FileName>reinstall_app.c</FileName>{NL}              <FileType>1</FileType>{NL}              <FilePath>..\Application\reinstall_app.c</FilePath>{NL}            </File>' '            <File>{NL}              <FileName>reinstall_app.c</FileName>{NL}              <FileType>1</FileType>{NL}              <FilePath>..\Application\reinstall_app.c</FilePath>{NL}            </File>{NL}            <File>{NL}              <FileName>reinstall_tasks.c</FileName>{NL}              <FileType>1</FileType>{NL}              <FilePath>..\Application\reinstall_tasks.c</FilePath>{NL}            </File>'
Save
