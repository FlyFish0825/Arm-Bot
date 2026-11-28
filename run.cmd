@echo off
setlocal
cd /d "%~dp0"

set "build=build"

rem 本机工具链与第三方库位置，换机器时只改这一段。
set "PATH=D:\w64devkit\bin;%PATH%"
set "cmake=D:\cmake-4.1.1-windows-x86_64\bin\cmake.exe"

rem 已编译过就直接运行，不再编译；只有 exe 不存在时才自动配置和构建一次。
if exist "%build%\arm_demo.exe" (
    "%build%\arm_demo.exe" "models\school\scene.xml" %*
    if errorlevel 1 goto failed
    exit /b 0
)

if not exist "%build%\CMakeCache.txt" (
    "%cmake%" -S . -B "%build%" -G Ninja -DCMAKE_C_COMPILER=D:/w64devkit/bin/cc.exe -DCMAKE_CXX_COMPILER=D:/w64devkit/bin/g++.exe -DCMAKE_BUILD_TYPE=Debug -DEigen3_DIR=E:/software/Pinocchio/prefix/share/eigen3/cmake -DArmControl_DIR=E:/software/ArmControl/lib/cmake/ArmControl -Dtinyxml2_DIR=E:/software/TinyXML2/lib/cmake/tinyxml2 -DRBDL_DIR=E:/software/RBDL/cmake -DCUSTOM_RBDL_PATH=E:/software/RBDL -Druckig_DIR=E:/software/Ruckig/lib/cmake/ruckig -Ddaqp_DIR=E:/software/DAQP/cmake -DLAB_SDK=E:/software/UR5e_MuJoCo_Lab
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
