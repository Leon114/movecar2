@echo off
set "MAIX_RUNTIME=C:\Users\lxy\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\pythonw.exe"
if exist "%MAIX_RUNTIME%" (
    start "" "%MAIX_RUNTIME%" "%~dp0pc_switch.py"
) else (
    py "%~dp0pc_switch.py"
)
