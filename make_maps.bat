@echo off
rem Adds the AI to the maps it knows in a folder (choose it, or drop the folder on this file).
setlocal
cd /d "%~dp0"
set "PY="
if exist "..\slide-ai\python\python.exe" set "PY=..\slide-ai\python\python.exe"
if not defined PY if exist "..\slide_ai_v2\python\python.exe" set "PY=..\slide_ai_v2\python\python.exe"
if not defined PY (
    where py >nul 2>nul && set "PY=py -3"
)
if not defined PY (
    where python >nul 2>nul && set "PY=python"
)
if not defined PY (
    echo Python was not found. Install Python 3 from python.org, or the slide-ai project beside this folder.
    pause
    exit /b 1
)
%PY% tools\make_maps.py %*
pause
