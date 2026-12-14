cmake_minimum_required(VERSION 3.16)

project(Sentry2Communicator
    VERSION 1.0.0
    DESCRIPTION "Sentry2 上位机通信库：MCU/IMU 串口协议、数据包收发、本机进程间通信服务端与串口通信服务端"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# 目录约定
#   include/com + src/com : 通信核心（模板化串口协议 + 数据包定义 + CRC + 收包预处理），
#                           命名空间 s2c::com
#   include/ipc + src/ipc : 本机进程间通信服务端（共享内存 + 信号量 + robust 互斥量），
#                           命名空间 s2c::ipc
#   ipc_client/           : 自包含的独立 CMake 工程，本机进程间通信客户端、串口通信客户端
#                           及其使用示例；共享定义（serial_comm/SerialCommProtocol.hpp、
#                           serial_comm/SerialCommTypes.hpp、ipc/IpcLayout.hpp）也放在
#                           ipc_client/include，本工程反向引用这些文件
#   src/serial_comm_server.cpp : 串口通信服务端可执行程序入口
#   tools/                : MCU/IMU 串口链路自检程序与单轴力矩阶跃测试
#
# 依赖: SerialProtocol 用 libudev 读 USB iProduct 以筛选串口（需 libudev），
#       并以 std::thread 做收发/重连线程（需 Threads）。
# ---------------------------------------------------------------------------
find_package(Threads REQUIRED)
find_library(S2C_UDEV_LIBRARY udev)
if(NOT S2C_UDEV_LIBRARY)
    message(FATAL_ERROR "libudev not found（include/com/SerialProtocol.hpp 依赖它筛选串口）")
endif()

add_library(s2c SHARED
    src/com/CRC.cpp
    src/com/McuDataPreprocessor.cpp
    src/ipc/IpcServer.cpp
    src/serial_comm/SerialCommServer.cpp
    src/common/Debug/WatchdogFeed.cpp
    src/common/FrameRateCounter.cpp
)

target_include_directories(s2c PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include/com
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    # 共享定义（serial_comm/SerialCommProtocol.hpp、serial_comm/SerialCommTypes.hpp、
    # ipc/IpcLayout.hpp）
    ${CMAKE_CURRENT_SOURCE_DIR}/ipc_client/include
)

target_link_libraries(s2c PUBLIC ${S2C_UDEV_LIBRARY} Threads::Threads)

target_compile_options(s2c PRIVATE -Wall -Wextra -Wpedantic)

# 产物统一放到 build/ 根目录，便于 ./build/s2c_xxx 直接运行
set_target_properties(s2c PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)

message(STATUS "s2c 动态库输出目录: ${CMAKE_BINARY_DIR}")

# ---------------------------------------------------------------------------
# 串口链路自检（打印 MCU 反馈包全部字段与实际选中端口）
# ---------------------------------------------------------------------------
add_executable(s2c_test_serial_mcu tools/test_serial_mcu.cpp)
target_link_libraries(s2c_test_serial_mcu PRIVATE s2c)
target_compile_options(s2c_test_serial_mcu PRIVATE -Wall -Wextra -Wpedantic)

# ---------------------------------------------------------------------------
# 单轴力矩阶跃测试（交互输入力矩值，100Hz 发送并统计实际力矩极值）
# ---------------------------------------------------------------------------
add_executable(s2c_test_serial_mcu_torque tools/test_serial_mcu_torque.cpp)
target_link_libraries(s2c_test_serial_mcu_torque PRIVATE s2c)
target_compile_options(s2c_test_serial_mcu_torque PRIVATE -Wall -Wextra -Wpedantic)

# ---------------------------------------------------------------------------
# IMU 串口链路自检（打印 IMU 数据并周期发送心跳）
# ---------------------------------------------------------------------------
add_executable(s2c_test_serial_imu tools/test_serial_imu.cpp)
target_link_libraries(s2c_test_serial_imu PRIVATE s2c)
target_compile_options(s2c_test_serial_imu PRIVATE -Wall -Wextra -Wpedantic)

# ---------------------------------------------------------------------------
# 串口通信服务端（打开电控与 IMU 串口，300Hz 发送并发布完整快照）
# ---------------------------------------------------------------------------
add_executable(s2c_serial_comm_server src/serial_comm_server.cpp)
target_link_libraries(s2c_serial_comm_server PRIVATE s2c)
target_compile_options(s2c_serial_comm_server PRIVATE -Wall -Wextra -Wpedantic)

# ---------------------------------------------------------------------------
# 客户端工程（独立 CMake 工程）：作为子目录一起构建，使一份
# compile_commands.json 同时覆盖主工程与 ipc_client 的全部源文件。
# ipc_client 仍可脱离主工程单独 cmake 构建，产物在 ipc_client/build。
# ---------------------------------------------------------------------------
add_subdirectory(ipc_client)

# ---------------------------------------------------------------------------
# pitch 轴标定（直接使用串口通信器打开电控与 IMU 串口，收发原始协议包）
#
# 标定不经过串口通信服务端与 McuDataPreprocessor，读到的就是电控编码器原始角度与
# IMU 原始数据；运行前停止 s2c_serial_comm_server（串口独占）。
# 用 AXIS_MODE_TORQUE_PLUS_PID 指定 pitch 位置，按斜坡 + 停稳方式采样并拟合接收映射，
# 输出 McuDataPreprocessor 的默认值替换片段。
# 运行: ./build/s2c_pitch_calibration [--mcu-port <设备节点>] [--imu-port <设备节点>]
# ---------------------------------------------------------------------------
add_executable(s2c_pitch_calibration tools/pitch_calibration.cpp src/serial_comm/PitchCalibration.cpp)
target_include_directories(s2c_pitch_calibration PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(s2c_pitch_calibration PRIVATE s2c)
target_compile_options(s2c_pitch_calibration PRIVATE -Wall -Wextra -Wpedantic)
