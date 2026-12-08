@echo off
chcp 65001 >nul
cd /d "%~dp0pc_controller"
echo =================================================================
echo   PC-USB 连接环境、零穿围栏与 2.5km 任务引擎自检 (v4.6)
echo =================================================================
echo [1/4] 检查 Python 3 ...
python --version
echo.
echo [2/4] 检查 ADB 设备列表 ...
adb devices -l
if errorlevel 1 (
    echo [提示] 系统未找到 adb，请将 adb.exe 和两个 dll 放入 pc_controller 文件夹或加入 PATH。
)
echo.
echo [3/4] 检查手机端极简接收器 (com.hkd.usbbridge) 安装与模拟位置权限 ...
adb shell pm list packages com.hkd.usbbridge
adb shell appops get com.hkd.usbbridge android:mock_location
echo.
echo [4/4] 运行 22 项全链路、围栏碰撞与 2必打+1选经 任务测试 ...
python test_suite.py
pause
