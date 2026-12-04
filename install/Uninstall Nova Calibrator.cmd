@echo off
rem Starts Uninstall.ps1 with Windows PowerShell. "Install Nova Calibrator.cmd"
rem says why a launcher is necessary.
rem
rem Delayed expansion stays off so that a "!" in the folder name is kept.
setlocal DisableDelayedExpansion
rem A window of PowerShell 7 gives its module folders to this one, and Windows
rem PowerShell cannot load some of its own commands from them. Without the
rem variable, Windows PowerShell uses its default folders.
set "PSModulePath="
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0Uninstall.ps1" %*
set "result=%errorlevel%"
if not "%result%"=="0" (
    echo.
    echo The uninstaller did not finish. Refer to README-INSTALL.txt.
    pause
)
exit /b %result%
