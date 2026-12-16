@echo off
cd /d %~dp0
copy /Y Arm_task.c ..\..\application\Arm_task.c
copy /Y Arm_task.h ..\..\application\Arm_task.h
echo RESTORED
pause
