@echo off
setlocal
chcp 65001 >nul
if exist "%USERPROFILE%\anaconda3\python.exe" (
    "%USERPROFILE%\anaconda3\python.exe" -X utf8 "%~dp0pico_relay.py" %*
) else (
    py -3 -X utf8 "%~dp0pico_relay.py" %*
)
if errorlevel 1 pause
