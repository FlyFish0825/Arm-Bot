@echo off
setlocal
cd /d "%~dp0"
set "PATH=D:\w64devkit\bin;%PATH%"
set "cmake=D:\cmake-4.1.1-windows-x86_64\bin\cmake.exe"
set "build=build"

if not exist "%build%\CMakeCache.txt" (
    "%cmake%" -S . -B "%build%" -G Ninja -DCMAKE_CXX_COMPILER=D:/w64devkit/bin/g++.exe -DCMAKE_BUILD_TYPE=Debug
    if errorlevel 1 goto failed
)
"%cmake%" --build "%build%"
if errorlevel 1 goto failed
"%build%\ur5e_demo.exe" "models\ur5e\scene.xml" %*
if errorlevel 1 goto failed
exit /b 0

:failed
if "%~1"=="" pause
exit /b 1
