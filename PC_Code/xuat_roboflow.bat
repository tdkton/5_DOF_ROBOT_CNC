@echo off
rem Xuat anh mau phoi camera 2 de tai len Roboflow. Nhap dup file nay.
cd /d "%~dp0"
.venv\Scripts\python.exe tools\cam2_roboflow.py %*
pause
