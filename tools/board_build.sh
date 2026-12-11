#!/bin/sh
# 板上编译脚本（RK3506，armv7l，无 cmake）：编译探针与小范围移动测试，产物放 build/。
# 用法：在 /opt/armbot 下执行 sh build.sh
set -e
cd "$(dirname "$0")"

CXX=${CXX:-g++}
mkdir -p build

HAL_SRC="src/hal/hal_types.cpp src/hal/can_transport.cpp src/hal/realman_joint_driver.cpp src/hal/realtime_loop.cpp src/hal/arm_hal.cpp src/hal/socketcan_transport.cpp"

$CXX -std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic -Isrc \
    $HAL_SRC tools/board_probe.cpp -o build/board_probe

$CXX -std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic -Isrc \
    $HAL_SRC tools/board_move_test.cpp -o build/board_move_test

$CXX -std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic -Isrc \
    src/hal/hal_types.cpp src/hal/can_transport.cpp src/hal/socketcan_transport.cpp \
    src/hal/realman_joint_driver.cpp tools/board_pipeline_test.cpp -o build/board_pipeline_test

$CXX -std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic -Isrc -Itools \
    $HAL_SRC tools/gripper_modbus.cpp tools/abcp_board_service.cpp -o build/abcp_service

echo "编译完成：$(pwd)/build/board_probe $(pwd)/build/board_move_test"
