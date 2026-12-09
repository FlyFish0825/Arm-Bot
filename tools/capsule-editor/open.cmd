@echo off
setlocal
for %%I in ("%~dp0..\..\build\capsule-editor\index.html") do set "editor=%%~fI"
if not exist "%editor%" (
    echo The offline editor is missing. Run npm ci and npm run build in:
    echo "%~dp0"
    pause
    exit /b 1
)

set "edge=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
if not exist "%edge%" set "edge=%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"
if exist "%edge%" (
    start "" "%edge%" "%editor%"
) else (
    start "" "%editor%"
)
