@echo off
rem TJC serial screen sender over COM2 (mirrors ESP32 TJC_Task)
rem Usage: TJC_Com2_Sender.bat [-Port COM2] [-Baud 115200] [-SkipBoot] [-DryRun]
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0TJC_Com2_Sender.ps1" %*
echo.
pause
