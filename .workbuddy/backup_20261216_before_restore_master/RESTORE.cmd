@echo off
cd /d %~dp0
copy /Y Arm_task.c ..\..\application\Arm_task.c
copy /Y Arm_task.h ..\..\application\Arm_task.h
copy /Y arm_set_behaviour.c ..\..\application\arm_set_behaviour.c
echo RESTORED
pause
