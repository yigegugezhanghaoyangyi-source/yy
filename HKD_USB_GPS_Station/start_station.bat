@echo off
chcp 65001 >nul
cd /d "%~dp0pc_controller"
echo =================================================================
echo   黄科大南校区 PC-USB 巡航总控台 v4.6 (2.5km · 2必打+1选经)
echo =================================================================
python --version >nul 2>&1
if errorlevel 1 (
    echo [错误] 未检测到 Python 3，请先安装 Python 3 并勾选 Add to PATH。
    pause
    exit /b 1
)
python gui_station.py
pause
