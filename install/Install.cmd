@echo off
rem Starts Install.ps1 with Windows PowerShell.
rem
rem Windows refuses a script that is started directly when the execution policy
rem of the PC is "Restricted", which is the default, and "Run with PowerShell"
rem no longer sets the policy aside. The policy does not apply to this file, and
rem the bypass below holds for this one start only: it does not change the PC.
rem
rem Delayed expansion stays off so that a "!" in the folder name is kept.
setlocal DisableDelayedExpansion
rem A window of PowerShell 7 gives its module folders to this one, and Windows
rem PowerShell cannot load some of its own commands from them. Without the
rem variable, Windows PowerShell uses its default folders.
set "PSModulePath="
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0Install.ps1" %*
set "result=%errorlevel%"
if not "%result%"=="0" (
    echo.
    echo The installer did not finish. Refer to README-INSTALL.txt.
    pause
)
exit /b %result%
