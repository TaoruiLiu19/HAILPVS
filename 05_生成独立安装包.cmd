@echo off
setlocal
cd /d "%~dp0"
if not defined HAILPVS_PYTHON set "HAILPVS_PYTHON=python"
"%HAILPVS_PYTHON%" -B -m integration.manage standalone %*
exit /b %errorlevel%
