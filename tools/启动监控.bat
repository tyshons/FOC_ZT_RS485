@echo off
chcp 65001 >nul
cd /d "%~dp0"

echo ============================================
echo   FOC_ZT_RS485 上位机串口实时监控
echo ============================================
echo.

REM 使用 Anaconda 的 Python（已安装 pyserial）
set PY="D:\AAA-software\Anaconda\python.exe"

if not exist %PY% (
    echo 错误: 找不到 Python 环境 D:\AAA-software\Anaconda\python.exe
    echo 请手动执行: python monitor.py [COM口]
    pause
    exit /b 1
)

%PY% monitor.py %*

pause
