// test_link.cpp — 串口协议层测试
//
// 用 pty 对建立真实链路，验证: 帧同步与 CRC 校验、校验失败后丢弃并重新同步、
// 一次写入多帧、发送帧的帧头/data_size/CRC8，以及 IMU 的 CRC32 帧。
#include "Communications.hpp"
#include "test_support.hpp"

#include <chrono>
#include <cstring>
#include <iostream>
#include <vector>

namespace {

using namespace bcl;
using namespace bcl_test;

com::mcu::ReceivePacket sampleMcuPacket(float pitch_position) {
    com::mcu::ReceivePacket packet{};
    packet.data_size = sizeof(com::mcu::ReceivePacket) - 3 - 1 - 1;
    packet.focus_distance = 15.5f;
    packet.yaw_big_position = 2.5;
    packet.yaw_big_velocity = -1.25f;
    packet.yaw_big_torque = 0.75f;
    packet.yaw_big_temperature = 43;
    packet.roll_position = 0.125f;
    packet.roll_velocity = 0.5f;
    packet.roll_torque = -0.25f;
    packet.roll_temperature = 44;
    packet.yaw_small_position = -0.375f;
    packet.yaw_small_velocity = 1.5f;
    packet.yaw_small_torque = -2.0f;
    packet.yaw_small_temperature = 45;
    packet.pitch_position = pitch_position;
    packet.pitch_velocity = -0.5f;
    packet.pitch_torque = 1.0f;
    packet.pitch_temperature = 46;
    packet.chassis_imu_yaw = 1.5f;
    packet.chassis_imu_omega = -2.0f;
    packet.chassis_imu_omega_x = 0.75f;
    packet.chassis_imu_omega_y = -1.25f;
    packet.chassis_imu_omega_z = -2.0f;
    packet.chassis_imu_quaternion_w = 0.5f;
    packet.chassis_imu_quaternion_x = -0.5f;
    packet.chassis_imu_quaternion_y = 0.5f;
    packet.chassis_imu_quaternion_z = 0.5f;
    packet.mark = 5;
    packet.color = 1;
    packet.tracking_switch = 1;
    packet.gimbal_controllable = 2;
    return packet;
}

// 合法帧被完整送达回调
void testMcuReceiveValidFrame() {
    std::cout << "[test] MCU 合法帧送达回调" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::mcu::ReceivePacket> sink;
    com::McuCommunication serial(
        [&](const com::mcu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    BCL_CHECK(serial.isOpen());
    BCL_CHECK(serial.portName() == pty.slave_path);

    const auto frame = makeMcuReceiveFrame(sampleMcuPacket(0.75f));
    writeAll(pty.master_fd, frame.data(), frame.size());
    BCL_CHECK(waitFor([&] { return sink.size() >= 1; }, std::chrono::milliseconds(1000)));

    const com::mcu::ReceivePacket received = sink.at(0);
    BCL_CHECK(received.data_size == sizeof(com::mcu::ReceivePacket) - 3 - 1 - 1);
    BCL_CHECK(received.focus_distance == 15.5f);
    // 四个关节
    BCL_CHECK(received.yaw_big_position == 2.5);
    BCL_CHECK(received.yaw_big_velocity == -1.25f);
    BCL_CHECK(received.yaw_big_torque == 0.75f);
    BCL_CHECK(received.yaw_big_temperature == 43);
    BCL_CHECK(received.roll_position == 0.125f);
    BCL_CHECK(received.roll_velocity == 0.5f);
    BCL_CHECK(received.roll_torque == -0.25f);
    BCL_CHECK(received.roll_temperature == 44);
    BCL_CHECK(received.yaw_small_position == -0.375f);
    BCL_CHECK(received.yaw_small_velocity == 1.5f);
    BCL_CHECK(received.yaw_small_torque == -2.0f);
    BCL_CHECK(received.yaw_small_temperature == 45);
    BCL_CHECK(received.pitch_position == 0.75f);
    BCL_CHECK(received.pitch_velocity == -0.5f);
    BCL_CHECK(received.pitch_torque == 1.0f);
    BCL_CHECK(received.pitch_temperature == 46);
    // 底盘 IMU 与状态位
    BCL_CHECK(received.chassis_imu_yaw == 1.5f);
    BCL_CHECK(received.chassis_imu_omega == -2.0f);
    BCL_CHECK(received.chassis_imu_omega_x == 0.75f);
    BCL_CHECK(received.chassis_imu_omega_y == -1.25f);
    BCL_CHECK(received.chassis_imu_omega_z == -2.0f);
    BCL_CHECK(received.chassis_imu_quaternion_w == 0.5f);
    BCL_CHECK(received.chassis_imu_quaternion_x == -0.5f);
    BCL_CHECK(received.chassis_imu_quaternion_y == 0.5f);
    BCL_CHECK(received.chassis_imu_quaternion_z == 0.5f);
    BCL_CHECK(received.mark == 5);
    BCL_CHECK(received.color == 1);
    BCL_CHECK(received.tracking_switch == 1);
    BCL_CHECK(received.gimbal_controllable == 2);
    BCL_CHECK(received.crc8 == frame.back());

    serial.stopWorker();
    closePtyPair(pty);
}

// 串口输出缓冲被填满时，sendData 不会无限重试，返回 false
void testMcuSendShortWriteFailure() {
    std::cout << "[test] 串口发送短写失败" << std::endl;
    PtyPair pty = makePtyPair();
    com::McuCommunication serial(
        [](const com::mcu::ReceivePacket&) {}, false, pty.slave_path);

    bool failed = false;
    for (int i = 0; i < 1000 && !failed; ++i) {
        com::mcu::SendPacket packet{};
        packet.pitch_torque = static_cast<float>(i);
        failed = !serial.sendData(packet);
    }
    BCL_CHECK(failed);

    serial.stopWorker();
    closePtyPair(pty);
}

// CRC 错误帧之后紧跟的合法帧不能被丢弃（重同步必须扫描整个缓冲区）
void testMcuAdjacentFrameAfterCrcError() {
    std::cout << "[test] CRC 错误后紧跟的合法帧" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::mcu::ReceivePacket> sink;
    com::McuCommunication serial(
        [&](const com::mcu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    auto bad = makeMcuReceiveFrame(sampleMcuPacket(0.5f));
    bad.back() ^= 0xFF;
    const auto good = makeMcuReceiveFrame(sampleMcuPacket(1.5f));
    std::vector<uint8_t> combined = bad;
    combined.insert(combined.end(), good.begin(), good.end());
    writeAll(pty.master_fd, combined.data(), combined.size());

    BCL_CHECK(waitFor([&] { return sink.size() >= 1; }, std::chrono::milliseconds(1000)));
    BCL_CHECK(sink.size() == 1);
    BCL_CHECK(sink.at(0).pitch_position == 1.5f);

    serial.stopWorker();
    closePtyPair(pty);
}

// data_size 与 ReceivePacket 长度不一致的帧（即使 CRC 正确）不能进入回调
void testMcuWrongDataSizeRejected() {
    std::cout << "[test] data_size 与结构体长度不一致" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::mcu::ReceivePacket> sink;
    com::McuCommunication serial(
        [&](const com::mcu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    com::mcu::ReceivePacket packet = sampleMcuPacket(2.5f);
    packet.data_size = 42;
    const size_t frame_length = 3 + 1 + 42 + 1;
    uint8_t* raw = reinterpret_cast<uint8_t*>(&packet);
    raw[frame_length - 1] = com::CRC8_Check_Sum(raw, frame_length - 1);
    writeAll(pty.master_fd, raw, frame_length);

    BCL_CHECK(!waitFor([&] { return sink.size() >= 1; }, std::chrono::milliseconds(200)));
    BCL_CHECK(sink.size() == 0);

    serial.stopWorker();
    closePtyPair(pty);
}

// CRC 错误的帧被丢弃，随后的垃圾字节之后仍能重新同步到合法帧
void testMcuCrcFailureAndResync() {
    std::cout << "[test] CRC 校验失败丢弃与垃圾字节后重新同步" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::mcu::ReceivePacket> sink;
    com::McuCommunication serial(
        [&](const com::mcu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    const auto first = makeMcuReceiveFrame(sampleMcuPacket(0.25f));
    writeAll(pty.master_fd, first.data(), first.size());
    BCL_CHECK(waitFor([&] { return sink.size() >= 1; }, std::chrono::milliseconds(1000)));

    // 破坏帧尾 CRC
    auto corrupted = makeMcuReceiveFrame(sampleMcuPacket(1.25f));
    corrupted.back() ^= 0xFF;
    writeAll(pty.master_fd, corrupted.data(), corrupted.size());
    BCL_CHECK(!waitFor([&] { return sink.size() >= 2; }, std::chrono::milliseconds(200)));

    // 垃圾字节（末两字节故意是前导的前两个字节）之后跟一帧合法数据
    const std::vector<uint8_t> junk = {0x00, 0x11, 0x22, 0x33, 0x44, 0x42, 0x52};
    const auto second = makeMcuReceiveFrame(sampleMcuPacket(2.25f));
    std::vector<uint8_t> combined = junk;
    combined.insert(combined.end(), second.begin(), second.end());
    writeAll(pty.master_fd, combined.data(), combined.size());
    BCL_CHECK(waitFor([&] { return sink.size() >= 2; }, std::chrono::milliseconds(1000)));
    BCL_CHECK(sink.at(1).pitch_position == 2.25f);

    serial.stopWorker();
    closePtyPair(pty);
}

// 一次写入两帧（黏包）时两帧都被处理
void testMcuMultipleFramesInOneWrite() {
    std::cout << "[test] 一次写入多帧全部处理" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::mcu::ReceivePacket> sink;
    com::McuCommunication serial(
        [&](const com::mcu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    const auto frame_a = makeMcuReceiveFrame(sampleMcuPacket(0.1f));
    const auto frame_b = makeMcuReceiveFrame(sampleMcuPacket(0.2f));
    std::vector<uint8_t> combined = frame_a;
    combined.insert(combined.end(), frame_b.begin(), frame_b.end());
    writeAll(pty.master_fd, combined.data(), combined.size());

    BCL_CHECK(waitFor([&] { return sink.size() >= 2; }, std::chrono::milliseconds(1000)));
    BCL_CHECK(sink.at(0).pitch_position == 0.1f);
    BCL_CHECK(sink.at(1).pitch_position == 0.2f);

    serial.stopWorker();
    closePtyPair(pty);
}

// 发送帧的帧头、data_size 与 CRC8 正确
void testMcuSendFrame() {
    std::cout << "[test] MCU 发送帧 CRC8" << std::endl;
    PtyPair pty = makePtyPair();
    com::McuCommunication serial(
        [](const com::mcu::ReceivePacket&) {}, false, pty.slave_path);

    com::mcu::SendPacket packet;
    packet.lens_heater_enable = 1;
    packet.shutter_release = 1;
    packet.yaw_big_mode = com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    packet.yaw_big_target_position = 1.25;
    packet.yaw_big_target_velocity = -0.5f;
    packet.yaw_big_torque = 2.0f;
    packet.roll_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
    packet.roll_target_position = -0.375f;
    packet.roll_target_velocity = 0.625f;
    packet.roll_torque = -1.5f;
    packet.yaw_small_mode = com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    packet.yaw_small_target_position = -0.25f;
    packet.yaw_small_target_velocity = 0.75f;
    packet.yaw_small_torque = 0.5f;
    packet.pitch_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
    packet.pitch_target_position = 0.125f;
    packet.pitch_target_velocity = -1.25f;
    packet.pitch_torque = 3.0f;
    packet.fold_control = 0x05;
    packet.displacement_target_velocity_x = 0.75f;
    packet.displacement_target_velocity_y = -1.5f;
    packet.displacement_target_velocity_yaw = 0.25f;

    BCL_CHECK(serial.sendData(packet));
    const std::vector<uint8_t> sent =
        readWithTimeout(pty.master_fd, sizeof(packet), std::chrono::milliseconds(1000));
    BCL_CHECK(sent.size() == sizeof(packet));
    BCL_CHECK(sizeof(packet) == 77);
    BCL_CHECK(sent[0] == 0x42);
    BCL_CHECK(sent[1] == 0x52);
    BCL_CHECK(sent[2] == com::mcu::PROTOCOL_VERSION);
    BCL_CHECK(sent[3] == 72);
    const uint8_t crc = com::CRC8_Check_Sum(sent.data(), sent.size() - 1);
    BCL_CHECK(sent.back() == crc);
    BCL_CHECK(std::memcmp(sent.data(),
                          reinterpret_cast<const uint8_t*>(&packet),
                          sizeof(packet)) == 0);

    closePtyPair(pty);
}

// IMU 接收帧（CRC32）送达回调；心跳发送帧的 CRC32 正确
void testImuReceiveAndSend() {
    std::cout << "[test] IMU 接收帧与心跳帧 CRC32" << std::endl;
    PtyPair pty = makePtyPair();
    PacketSink<com::imu::ReceivePacket> sink;
    com::ImuCommunication serial(
        [&](const com::imu::ReceivePacket& packet) { sink.push(packet); },
        true, pty.slave_path);

    com::imu::ReceivePacket packet{};
    packet.gx = 0.1f;
    packet.gy = 0.2f;
    packet.gz = 0.3f;
    packet.ax = 0.4f;
    packet.ay = 0.5f;
    packet.az = 9.81f;
    packet.euler_yaw = 1.125;
    packet.euler_pitch = -0.25;
    packet.euler_roll = 0.0625;
    packet.dt_one_tenth_ms = 1234;

    const auto frame = makeImuReceiveFrame(packet);
    writeAll(pty.master_fd, frame.data(), frame.size());
    BCL_CHECK(waitFor([&] { return sink.size() >= 1; }, std::chrono::milliseconds(1000)));

    const com::imu::ReceivePacket received = sink.at(0);
    BCL_CHECK(received.data_size == sizeof(packet) - 3 - 1 - 4);
    BCL_CHECK(received.gx == 0.1f);
    BCL_CHECK(received.gz == 0.3f);
    BCL_CHECK(received.az == 9.81f);
    BCL_CHECK(received.euler_yaw == 1.125);
    BCL_CHECK(received.euler_pitch == -0.25);
    BCL_CHECK(received.euler_roll == 0.0625);
    BCL_CHECK(received.dt_one_tenth_ms == 1234);

    com::imu::SendPacket heartbeat;
    BCL_CHECK(serial.sendData(heartbeat));
    const std::vector<uint8_t> sent =
        readWithTimeout(pty.master_fd, sizeof(heartbeat), std::chrono::milliseconds(1000));
    BCL_CHECK(sent.size() == sizeof(heartbeat));
    BCL_CHECK(sent[0] == 0xA7);
    BCL_CHECK(sent[1] == 0xB6);
    BCL_CHECK(sent[2] == 0xC5);
    BCL_CHECK(sent[3] == 0);
    const uint32_t crc = com::CRC32_Calculate(sent.data(), sent.size() - 4);
    BCL_CHECK(std::memcmp(sent.data() + sent.size() - 4, &crc, 4) == 0);

    serial.stopWorker();
    closePtyPair(pty);
}

}  // namespace

int main() {
    testMcuReceiveValidFrame();
    testMcuSendShortWriteFailure();
    testMcuAdjacentFrameAfterCrcError();
    testMcuWrongDataSizeRejected();
    testMcuCrcFailureAndResync();
    testMcuMultipleFramesInOneWrite();
    testMcuSendFrame();
    testImuReceiveAndSend();
    std::cout << "所有串口协议层测试通过" << std::endl;
    return 0;
}
