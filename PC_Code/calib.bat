@echo off
rem calib <nap|nha|nap_nha|nap_test_nha> <confirm|no_confirm> [--slot 2] [--override 0.35] [--real --confirm-home] [--yes] [--preview]
"%~dp0.venv\Scripts\python.exe" "%~dp0calibration\calib.py" %*
