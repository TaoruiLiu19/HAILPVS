@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

echo ============================================
echo  HAILPVS 回归测试（按文件分批运行）
echo  每个测试文件使用独立进程，界面测试使用 Qt 离屏模式。
echo ============================================
echo.

set PY=E:\python\Python312\python.exe
if not exist "%PY%" set PY=python

set QT_QPA_PLATFORM=offscreen
set FAILED=0
for %%f in (tests\test_*.py) do (
    echo ---- %%f ----
    "%PY%" -m pytest "%%f" -q
    if errorlevel 1 set FAILED=1
)

echo.
if "%FAILED%"=="1" (
    echo [结果] 存在失败用例
    exit /b 1
) else (
    echo [结果] 全部测试通过
    exit /b 0
)
