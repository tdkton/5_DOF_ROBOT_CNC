@echo off
rem Chup mau phoi huan luyen YOLO bang camera 2 (khong noi PLC). Nhap dup file nay.
cd /d "%~dp0"
.venv\Scripts\python.exe GUI_camera2.py || pause
