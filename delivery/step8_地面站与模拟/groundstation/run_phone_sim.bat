@echo off
chcp 65001 >nul
cd /d "%~dp0"
"C:\Users\ASUS\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe" phone_control.py --sim
pause
