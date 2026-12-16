@echo off
cd /d %~dp0
copy /Y Arm_task.c ..\..\application\Arm_task.c
echo RESTORED
pause
