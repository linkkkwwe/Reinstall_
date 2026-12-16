@echo off
cd /d %~dp0
copy /Y arm_control.h ..\..\application\arm_control.h
echo RESTORED
pause
