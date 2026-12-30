@echo off
rem Cai moi truong train YOLO rieng (.venv_yolo), khong dung cham .venv cua GUI. Tai khoang 3 GB, cache de tren o chua project.
cd /d "%~dp0.."
set "TEMP=%CD%\yolo\cache"
set "TMP=%CD%\yolo\cache"
set "PIP_CACHE_DIR=%CD%\yolo\cache\pip"
if not exist yolo\cache mkdir yolo\cache
if not exist .venv_yolo\Scripts\python.exe .venv\Scripts\python.exe -m venv .venv_yolo || goto loi
.venv_yolo\Scripts\python.exe -m pip install --upgrade pip || goto loi
.venv_yolo\Scripts\python.exe -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126 || goto loi
.venv_yolo\Scripts\python.exe -m pip install ultralytics pyyaml onnx onnxslim onnxruntime || goto loi
.venv_yolo\Scripts\python.exe -c "import torch, ultralytics; print('torch', torch.__version__, '| ultralytics', ultralytics.__version__, '| GPU:', torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'KHONG THAY')"
echo XONG.
pause
exit /b 0
:loi
echo CAI LOI - doc dong bao loi phia tren.
pause
exit /b 1
