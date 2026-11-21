@echo off
setlocal
cd /d "%~dp0"
set "PATH=D:\w64devkit\bin;%PATH%"
set "cmake=D:\cmake-4.1.1-windows-x86_64\bin\cmake.exe"
set "build=E:\software\UR5e_MuJoCo_Lab\cpp_demo_build"

if not exist "%build%\CMakeCache.txt" (
    "%cmake%" -S . -B "%build%" -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
    if errorlevel 1 goto failed
)
"%cmake%" --build "%build%"
if errorlevel 1 goto failed
"%build%\ur5e_demo.exe" "universal_robots_ur5e\scene.xml" %*
if errorlevel 1 goto failed
exit /b 0

:failed
if "%~1"=="" pause
exit /b 1
