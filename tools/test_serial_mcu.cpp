// tools/test_serial_mcu.cpp — MCU 串口链路自检
//
// 打印每帧 MCU 反馈包的全部字段（对焦距离、四个关节的位置/速度/力矩/温度、底盘 IMU
// 与状态位）以及实际选中的串口（include/com/SerialProtocol.hpp
// 的 isOpen() / portName() 就是给本程序排查"到底选中/打开了哪个口"用的），
// 10ms 周期向电控发送一帧（镜头加热器开、快门关、四轴仅力矩、零目标、零力矩）。
//
// 运行: ./build/bcl_test_serial_mcu，Ctrl+C 退出

#include "Communications.hpp"

#include <atomic>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>

namespace bcl {
namespace {

std::atomic<bool> keep_running{true};

void signalHandler(int /*signum*/) { keep_running = false; }

void printAxes(const com::mcu::ReceivePacket& packet) {
    std::cout << "  yaw_big:     pos=" << packet.yaw_big_position
              << " vel=" << packet.yaw_big_velocity
              << " torque=" << packet.yaw_big_torque
              << " temp=" << static_cast<int>(packet.yaw_big_temperature) << " C" << std::endl;
    std::cout << "  roll:        pos=" << packet.roll_position
              << " vel=" << packet.roll_velocity
              << " torque=" << packet.roll_torque
              << " temp=" << static_cast<int>(packet.roll_temperature) << " C" << std::endl;
    std::cout << "  yaw_small:   pos=" << packet.yaw_small_position
              << " vel=" << packet.yaw_small_velocity
              << " torque=" << packet.yaw_small_torque
              << " temp=" << static_cast<int>(packet.yaw_small_temperature) << " C" << std::endl;
    std::cout << "  pitch:       pos=" << packet.pitch_position
              << " vel=" << packet.pitch_velocity
              << " torque=" << packet.pitch_torque
              << " temp=" << static_cast<int>(packet.pitch_temperature) << " C" << std::endl;
}

void onReceive(const com::mcu::ReceivePacket& packet) {
    // 整帧的浮点字段统一按 6 位小数打印
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "\n[Received Packet]" << std::endl;
    std::cout << "  frame_header1:      0x" << std::hex << std::uppercase
              << static_cast<int>(packet.frame_header1) << std::dec << std::endl;
    std::cout << "  frame_header2:      0x" << std::hex << std::uppercase
              << static_cast<int>(packet.frame_header2) << std::dec << std::endl;
    std::cout << "  protocol_version:   " << static_cast<int>(packet.protocol_version) << std::endl;
    std::cout << "  data_size:          " << static_cast<int>(packet.data_size) << std::endl;
    std::cout << "  focus_distance:     " << packet.focus_distance << " m" << std::endl;
    printAxes(packet);
    std::cout << "  chassis_imu_yaw:    " << packet.chassis_imu_yaw << std::endl;
    std::cout << "  chassis_imu_omega:  " << packet.chassis_imu_omega << " rad/s" << std::endl;
    std::cout << "  chassis_imu_omega3: [" << packet.chassis_imu_omega_x << ", "
              << packet.chassis_imu_omega_y << ", " << packet.chassis_imu_omega_z << "] rad/s" << std::endl;
    std::cout << "  chassis_imu_quat:   [" << packet.chassis_imu_quaternion_w << ", "
              << packet.chassis_imu_quaternion_x << ", " << packet.chassis_imu_quaternion_y << ", "
              << packet.chassis_imu_quaternion_z << "]" << std::endl;
    std::cout << "  mark:               " << static_cast<int>(packet.mark) << std::endl;
    std::cout << "  color:              " << static_cast<int>(packet.color) << std::endl;
    std::cout << "  tracking_switch:    " << static_cast<int>(packet.tracking_switch) << std::endl;
    std::cout << "  gimbal_controllable:" << static_cast<int>(packet.gimbal_controllable) << std::endl;
    std::cout << "  crc8:               0x" << std::hex << std::uppercase
              << static_cast<int>(packet.crc8) << std::dec << std::endl;
    std::cout << std::endl;
}

}  // namespace
}  // namespace bcl

// main() 必须留在全局命名空间（否则不是程序入口）；
// 随后把 namespace bcl 内的名字引入作用域，便于 main() 直接使用。
using namespace bcl;

int main() {
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    std::cout << "Starting Serial Communication Test..." << std::endl;
    std::cout << "SendPacket size: " << sizeof(com::mcu::SendPacket) << " bytes" << std::endl;
    std::cout << "ReceivePacket size: " << sizeof(com::mcu::ReceivePacket) << " bytes" << std::endl;

    com::McuCommunication serial(onReceive);

    // 链路自检：构造即尝试选口/打开，这里把结果打出来（现场排查"为什么收不到"）
    std::cout << "Port open: " << (serial.isOpen() ? "yes" : "no")
              << ", port: " << (serial.portName().empty() ? "<none>" : serial.portName())
              << std::endl;

    std::cout << "Sending packets... (lens_heater=0, shutter=0, 四轴模式2、零目标、零力矩)" << std::endl;
    std::cout << "Press Ctrl+C to exit." << std::endl;

    int send_count = 0;
    while (keep_running) {
        com::mcu::SendPacket packet;
        // 默认初始化的 frame_header1/2、protocol_version、data_size 已自动设置
        packet.lens_heater_enable = 0;
        packet.shutter_release = 0;
        // ── 大 yaw：力矩与位置/速度内环模式 ──
        packet.yaw_big_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
        packet.yaw_big_target_position = 0.0;
        packet.yaw_big_target_velocity = 0.0f;
        packet.yaw_big_torque = 0.0f;
        // ── roll ──
        packet.roll_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
        packet.roll_target_position = 0.0f;
        packet.roll_target_velocity = 0.0f;
        packet.roll_torque = 0.0f;
        // ── 小 yaw ──
        packet.yaw_small_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
        packet.yaw_small_target_position = 0.0f;
        packet.yaw_small_target_velocity = 0.0f;
        packet.yaw_small_torque = 0.0f;
        // ── pitch ──
        packet.pitch_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
        packet.pitch_target_position = 0.0f;
        packet.pitch_target_velocity = 0.0f;
        packet.pitch_torque = 0.0f;
        // ── 云台收拢与底盘位移 ──
        packet.fold_control = 2;
        packet.displacement_target_velocity_x = 0.0f;
        packet.displacement_target_velocity_y = 0.0f;

        if (serial.sendData(packet)) {
            send_count++;
            if (send_count % 100 == 0) {
                std::cout << "Sent " << send_count << " packets..." << std::endl;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::cout << "\nExiting... Total packets sent: " << send_count << std::endl;

    return 0;
}
