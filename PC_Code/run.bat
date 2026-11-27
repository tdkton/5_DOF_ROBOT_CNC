@echo off
rem Chay mo phong robot 4 bac tu do + spindle (PyVista + Qt, GPU). Nhap dup file nay.
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Chua co moi truong .venv - tao moi va cai thu vien...
    python -m venv .venv || goto :err
    .venv\Scripts\python.exe -m pip install -r requirements.txt || goto :err
)
rem main.py tu chuyen doi lai CAD khi doi step_file trong config.ini
.venv\Scripts\python.exe main.py %* || goto :err
exit /b

:err
echo LOI - xem thong bao o tren.
pause
