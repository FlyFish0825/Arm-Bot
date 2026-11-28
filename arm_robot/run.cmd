@echo off
setlocal
cd /d "%~dp0"

set "build=build"

rem 已编译过就直接运行，不再编译；只有 exe 不存在时才自动配置和构建一次。
if exist "%build%\arm_demo.exe" (
    "%build%\arm_demo.exe" "models\school\scene.xml" %*
    if errorlevel 1 goto failed
    exit /b 0
)

set "env=%~dp0..\env"
if not exist "%env%\env.cmd" (
    echo Environment not found: "%env%\env.cmd"
    goto failed
)
call "%env%\env.cmd"

set "cmake=%env%\toolchain\cmake-4.5.1-windows-x86_64\bin\cmake.exe"
if not exist "%build%\CMakeCache.txt" (
    "%cmake%" -S . -B "%build%" -G Ninja -DCMAKE_CXX_COMPILER=%env%\toolchain\w64devkit\bin\g++.exe -DCMAKE_BUILD_TYPE=Debug -DEigen3_DIR=%ARM_EIGEN3_DIR% -Dcasadi_DIR=%ARM_CASADI_DIR% -DLAB_SDK=%ARM_LAB_SDK%
    if errorlevel 1 goto failed
)
"%cmake%" --build "%build%"
if errorlevel 1 goto failed
"%build%\arm_demo.exe" "models\school\scene.xml" %*
if errorlevel 1 goto failed
exit /b 0

:failed
if "%~1"=="" pause
exit /b 1