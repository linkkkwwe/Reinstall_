$ErrorActionPreference = 'Stop'
$enc = New-Object System.Text.UTF8Encoding($false)

$p = 'D:\mxproject\Reinstall\Application\reinstall_app.c'
$L = New-Object 'System.Collections.Generic.List[string]'
[System.IO.File]::ReadAllLines($p, $enc) | ForEach-Object { $L.Add($_) }
Write-Host ("before lines=" + $L.Count)

# 自底向上改，行号不受影响（下标 = 行号-1）

# L277 汇总故障
$L[276] = '        g_reinstall_motion_fault = arm_fault || chassis_fault || (g_reinstall_fault_mask != 0U);'

# L266 feed_fault
$L[265] = '            /* feed runs in feed_task */'

# L252 head_fault
$L[251] = '            /* pitch+friction run in head_task */'

# L233 yaw_fault
$L[232] = '            /* yaw runs in yaw_task */'

# L221-226 jiazhua block -> 1 行
$L.RemoveRange(220, 6)
$L.Insert(220, '        /* gripper runs in its own task (reinstall_tasks.c) */')

# L214-219 arm block -> 1 行
$L.RemoveRange(213, 6)
$L.Insert(213, '        /* arm runs in its own task (reinstall_tasks.c) */')

# L208 Arm_behaviour_mode_set
$L[207] = '        /* arm_control owned by arm_task; only arm_behaviour is written here */'

# L186-188 三个 tick 局部变量
$L.RemoveRange(185, 3)

# L178 后插入任务创建
$ins = [string[]]@(
'',
'    /* create per-module FreeRTOS tasks (static stacks) */',
'    if (!reinstall_tasks_create())',
'    {',
'        g_reinstall_startup_failure = 4U;',
'        return false;',
'    }'
)
$L.InsertRange(178, $ins)

# L50 后插入故障掩码定义
$L.Insert(50, 'volatile uint32_t g_reinstall_fault_mask;')

# L41-43 yaw/head/feed fault 静态变量
$L.RemoveRange(40, 3)

# L7 后插入 include
$L.Insert(7, '#include "reinstall_tasks.h"')

[System.IO.File]::WriteAllLines($p, $L, $enc)
Write-Host ("after  lines=" + $L.Count)

# ---- freertos.c: defaultTask -> Realtime-1 ----
$f2 = 'D:\mxproject\Reinstall\Core\Src\freertos.c'
$c2 = [System.IO.File]::ReadAllText($f2, $enc)
$o2 = '  .priority = (osPriority_t) osPriorityNormal,'
$n2 = ([regex]::Matches($c2, [regex]::Escape($o2))).Count
if ($n2 -ne 1) { Write-Host "FAIL freertos priority count=$n2"; exit 1 }
$c2 = $c2.Replace($o2, '  .priority = (osPriority_t)((int)osPriorityRealtime - 1),')
[System.IO.File]::WriteAllText($f2, $c2, $enc)
Write-Host 'OK freertos.c'

# ---- can_rx_service.c: High -> Realtime ----
$f3 = 'D:\mxproject\Reinstall\Services\CAN\can_rx_service.c'
$c3 = [System.IO.File]::ReadAllText($f3, $enc)
$o3 = '        .priority = osPriorityHigh'
$n3 = ([regex]::Matches($c3, [regex]::Escape($o3))).Count
if ($n3 -ne 1) { Write-Host "FAIL can_rx priority count=$n3"; exit 1 }
$c3 = $c3.Replace($o3, '        .priority = osPriorityRealtime')
[System.IO.File]::WriteAllText($f3, $c3, $enc)
Write-Host 'OK can_rx_service.c'

# ---- uvprojx: 加入 reinstall_tasks.c ----
$u = 'D:\mxproject\Reinstall\MDK-ARM\Reinstall.uvprojx'
$uc = [System.IO.File]::ReadAllText($u, $enc)
$nlU = if ($uc.Contains("`r`n")) { "`r`n" } else { "`n" }
$anchor = @(
'            <File>',
'              <FileName>reinstall_app.c</FileName>',
'              <FileType>1</FileType>',
'              <FilePath>..\Application\reinstall_app.c</FilePath>',
'            </File>'
) -join $nlU
$add = @(
'            <File>',
'              <FileName>reinstall_tasks.c</FileName>',
'              <FileType>1</FileType>',
'              <FilePath>..\Application\reinstall_tasks.c</FilePath>',
'            </File>'
) -join $nlU
$nu = ([regex]::Matches($uc, [regex]::Escape($anchor))).Count
if ($nu -ne 1) { Write-Host "FAIL uvprojx anchor count=$nu"; exit 1 }
$uc = $uc.Replace($anchor, $anchor + $nlU + $add)
[System.IO.File]::WriteAllText($u, $uc, $enc)
Write-Host 'OK uvprojx'
