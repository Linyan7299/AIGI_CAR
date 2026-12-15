@echo off
chcp 65001 >nul
cd /d D:\AIGI_CAR\groundstation
"C:\Users\ASUS\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe" phone_control.py --sim
pause
