@echo off
if exist "%~dp0cgcs.exe" (
    start "" /D "%~dp0" "%~dp0cgcs.exe" --robots
) else (
    start "" /D "%~dp0build\Release" "%~dp0build\Release\cgcs.exe" --robots
)
