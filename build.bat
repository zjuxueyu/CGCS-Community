@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
title CGCS Community - Windows x64
set "PSModulePath=%SystemRoot%\System32\WindowsPowerShell\v1.0\Modules;%ProgramFiles%\WindowsPowerShell\Modules"
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy Bypass -File "tools\windows\bootstrap.ps1" %*
set "rc=%errorlevel%"
if not "%rc%"=="0" echo Build did not finish. See the message above.
popd
if "%~1"=="" pause
exit /b %rc%
