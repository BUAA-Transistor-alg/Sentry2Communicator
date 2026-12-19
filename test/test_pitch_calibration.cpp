// test_pitch_calibration.cpp — pitch 轴位置映射标定端到端测试
//
// 用 pty 对模拟电控与 IMU 串口，PitchCalibrator 直接打开串口收发原始协议包:
//   · 电控按收到的位置目标把编码器设为目标值，并周期回传反馈
//   · IMU 输出 euler_pitch = kTrueScale * 编码器 + kTrueOffset
// 验证:
//   · 拟合得到的接收映射与模拟的真实映射一致
//   · 标定期间每条指令都满足约定: pitch 位置模式且速度/力矩前馈为 0，其余三轴仅力矩
//     且控制量为 0，拍摄控制关闭，底盘交给电控
//   · 拟合结果写回 McuDataPreprocessor 后，接收映射把编码器角度换算成测到的 IMU 角度，
//     发送方向的逆映射把 IMU 角度换算回编码器角度
//   · McuDataPreprocessor 的 pitch 位置映射默认值与当前标定值一致，且发送方向是
//     接收映射的逆映射
#include "McuDataPreprocessor.h"
#include "serial_comm/PitchCalibration.hpp"
#include "test_support.hpp"

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

namespace {

using namespace bcl;

// 模拟的接收映射: imu_pitch = kTrueScale * 编码器 + kTrueOffset
constexpr double kTrueScale = -0.985;
constexpr double kTrueOffset = -0.4321;

constexpr auto kFeedbackPeriod = std::chrono::milliseconds(5);

// 从 pty 主端读取标定程序发往电控的帧，记录最近一帧指令并按位置目标更新编码器
class SimulatedDevice {
public:
    SimulatedDevice(int mcu_master_fd, int imu_master_fd)
        : mcu_master_fd_(mcu_master_fd), imu_master_fd_(imu_master_fd)
        , mcu_thread_([this] { mcuLoop(); })
        , imu_thread_([this] { imuLoop(); }) {}

    ~SimulatedDevice() { stop(); }

    void stop() {
        if (stop_.exchange(true)) return;
        if (mcu_thread_.joinable()) mcu_thread_.join();
        if (imu_thread_.joinable()) imu_thread_.join();
    }

    com::mcu::SendPacket lastCommand() {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_command_;
    }

    uint64_t commandCount() {
        std::lock_guard<std::mutex> lock(mutex_);
        return command_count_;
    }

    // 收到的指令里不满足标定约定的帧数（应当为 0）
    uint64_t contractViolations() {
        std::lock_guard<std::mutex> lock(mutex_);
        return contract_violations_;
    }

private:
    // 标定约定: pitch 位置模式且速度/力矩前馈为 0，其余三轴仅力矩且控制量为 0，
    // 拍摄控制关闭，底盘交给电控
    static bool followsCalibrationContract(const com::mcu::SendPacket& packet) {
        return packet.pitch_mode == com::mcu::AXIS_MODE_TORQUE_PLUS_PID
            && packet.pitch_target_velocity == 0.0f
            && packet.pitch_torque == 0.0f
            && packet.yaw_big_mode == com::mcu::AXIS_MODE_TORQUE_ONLY
            && packet.roll_mode == com::mcu::AXIS_MODE_TORQUE_ONLY
            && packet.yaw_small_mode == com::mcu::AXIS_MODE_TORQUE_ONLY
            && packet.yaw_big_target_position == 0.0
            && packet.yaw_big_target_velocity == 0.0f
            && packet.yaw_big_torque == 0.0f
            && packet.roll_target_position == 0.0f
            && packet.roll_target_velocity == 0.0f
            && packet.roll_torque == 0.0f
            && packet.yaw_small_target_position == 0.0f
            && packet.yaw_small_target_velocity == 0.0f
            && packet.yaw_small_torque == 0.0f
            && packet.chassis_controllable == 1
            && packet.fold_control == 0
            && packet.displacement_target_velocity_x == 0.0f
            && packet.displacement_target_velocity_y == 0.0f
            && packet.displacement_target_velocity_yaw == 0.0f
            && packet.lens_heater_enable == 0
            && packet.shutter_release == 0;
    }

    void mcuLoop() {
        std::vector<uint8_t> buffer;
        auto next_feedback = std::chrono::steady_clock::now();
        while (!stop_.load(std::memory_order_acquire)) {
            struct pollfd pfd;
            pfd.fd = mcu_master_fd_;
            pfd.events = POLLIN;
            pfd.revents = 0;
            if (::poll(&pfd, 1, 2) > 0) {
                uint8_t temp[1024];
                const ssize_t n = ::read(mcu_master_fd_, temp, sizeof(temp));
                if (n > 0) {
                    buffer.insert(buffer.end(), temp, temp + n);
                    parseFrames(buffer);
                }
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_feedback) {
                sendMcuFeedback();
                next_feedback = now + kFeedbackPeriod;
            }
        }
    }

    // 解析标定程序发来的 SendPacket 帧（帧格式与串口协议一致）
    void parseFrames(std::vector<uint8_t>& buffer) {
        while (true) {
            size_t prefix = 0;
            bool found = false;
            while (prefix + 1 < buffer.size()) {
                if (buffer[prefix] == 0x42 && buffer[prefix + 1] == 0x52) {
                    found = true;
                    break;
                }
                ++prefix;
            }
            if (!found) {
                if (buffer.size() > 1) buffer.erase(buffer.begin(), buffer.end() - 1);
                return;
            }
            if (prefix > 0) buffer.erase(buffer.begin(), buffer.begin() + static_cast<long>(prefix));
            if (buffer.size() < 4) return;
            if (buffer[2] != com::mcu::PROTOCOL_VERSION) {
                buffer.erase(buffer.begin());
                continue;
            }
            const size_t data_size = buffer[3];
            if (data_size != sizeof(com::mcu::SendPacket) - 5) {
                buffer.erase(buffer.begin());
                continue;
            }
            const size_t frame_size = 3 + 1 + data_size + 1;
            if (buffer.size() < frame_size) return;
            const uint8_t crc = com::CRC8_Check_Sum(buffer.data(), frame_size - 1);
            if (crc != buffer[frame_size - 1]) {
                buffer.erase(buffer.begin());
                continue;
            }
            com::mcu::SendPacket packet{};
            std::memcpy(&packet, buffer.data(), sizeof(packet));
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<long>(frame_size));
            {
                std::lock_guard<std::mutex> lock(mutex_);
                last_command_ = packet;
                ++command_count_;
                if (!followsCalibrationContract(packet)) ++contract_violations_;
                if (packet.pitch_mode == com::mcu::AXIS_MODE_TORQUE_PLUS_PID) {
                    encoder_.store(packet.pitch_target_position, std::memory_order_release);
                }
            }
        }
    }

    void sendMcuFeedback() {
        com::mcu::ReceivePacket packet{};
        packet.pitch_position = encoder_.load(std::memory_order_acquire);
        packet.pitch_velocity = 0.0f;
        packet.pitch_torque = 0.0f;
        const std::vector<uint8_t> frame = bcl_test::makeMcuReceiveFrame(packet);
        bcl_test::writeAll(mcu_master_fd_, frame.data(), frame.size());
    }

    void imuLoop() {
        while (!stop_.load(std::memory_order_acquire)) {
            com::imu::ReceivePacket packet{};
            packet.euler_pitch = kTrueScale * static_cast<double>(encoder_.load(std::memory_order_acquire))
                                 + kTrueOffset;
            const std::vector<uint8_t> frame = bcl_test::makeImuReceiveFrame(packet);
            bcl_test::writeAll(imu_master_fd_, frame.data(), frame.size());
            std::this_thread::sleep_for(kFeedbackPeriod);
        }
    }

    int mcu_master_fd_;
    int imu_master_fd_;
    std::atomic<bool> stop_{false};
    std::atomic<float> encoder_{0.0f};
    std::mutex mutex_;
    com::mcu::SendPacket last_command_{};
    uint64_t command_count_ = 0;
    uint64_t contract_violations_ = 0;
    std::thread mcu_thread_;
    std::thread imu_thread_;
};

// 默认标定参数之外的小参数，便于测试在秒级完成
serial_comm::PitchCalibrator::Parameters fastParameters() {
    serial_comm::PitchCalibrator::Parameters parameters;
    parameters.target_min = -0.9f;
    parameters.target_max = -0.1f;
    parameters.fit_points = 8;
    parameters.search_iterations = 4;
    parameters.ramp_seconds = 0.02;
    parameters.settle_seconds = 0.05;
    parameters.post_sample_seconds = 0.01;
    return parameters;
}

void testCalibration() {
    std::printf("[test] pitch 标定端到端\n");
    bcl_test::PtyPair mcu_pty = bcl_test::makePtyPair();
    bcl_test::PtyPair imu_pty = bcl_test::makePtyPair();
    SimulatedDevice device(mcu_pty.master_fd, imu_pty.master_fd);

    serial_comm::PitchCalibrator calibrator(fastParameters(), mcu_pty.slave_path, imu_pty.slave_path);
    BCL_CHECK(calibrator.mcuPortName() == mcu_pty.slave_path);
    BCL_CHECK(calibrator.imuPortName() == imu_pty.slave_path);
    const serial_comm::PitchCalibrator::Result result = calibrator.run();

    BCL_CHECK(std::fabs(result.receive_fit.slope - kTrueScale) < 5e-3);
    BCL_CHECK(std::fabs(result.receive_fit.intercept - kTrueOffset) < 5e-3);
    BCL_CHECK(result.receive_fit.r_squared > 0.999);
    BCL_CHECK(!result.samples.empty());

    // 拟合结果写回预处理器后，接收映射应把编码器角度换算成测到的 IMU 角度，
    // 发送方向（逆映射）应把 IMU 角度换算回编码器角度
    com::McuDataPreprocessor fitted;
    fitted.pitch_position_scale = static_cast<float>(result.receive_fit.slope);
    fitted.pitch_position_offset = static_cast<float>(result.receive_fit.intercept);
    for (const serial_comm::PitchCalibrator::Sample& sample : result.samples) {
        BCL_CHECK(bcl_test::nearlyEqual(fitted.pitchPositionFromRaw(sample.raw_pitch),
                                        sample.imu_pitch, 2e-3));
        BCL_CHECK(bcl_test::nearlyEqual(fitted.pitchPositionToRaw(sample.imu_pitch),
                                        sample.raw_pitch, 2e-3));
    }

    // 标定期间发送的指令: pitch 位置模式，目标速度与力矩为 0，其余三轴仅力矩且零力矩
    const com::mcu::SendPacket command = device.lastCommand();
    BCL_CHECK(device.commandCount() > 50);
    BCL_CHECK(device.contractViolations() == 0);
    BCL_CHECK(command.pitch_mode == com::mcu::AXIS_MODE_TORQUE_PLUS_PID);
    BCL_CHECK(command.pitch_target_velocity == 0.0f);
    BCL_CHECK(command.pitch_torque == 0.0f);
    BCL_CHECK(command.yaw_big_mode == com::mcu::AXIS_MODE_TORQUE_ONLY);
    BCL_CHECK(command.roll_mode == com::mcu::AXIS_MODE_TORQUE_ONLY);
    BCL_CHECK(command.yaw_small_mode == com::mcu::AXIS_MODE_TORQUE_ONLY);
    BCL_CHECK(command.lens_heater_enable == 0);
    BCL_CHECK(command.shutter_release == 0);

    device.stop();
    bcl_test::closePtyPair(mcu_pty);
    bcl_test::closePtyPair(imu_pty);
}

void testPreprocessorDefaults() {
    std::printf("[test] pitch 位置映射默认值与逆映射\n");
    com::McuDataPreprocessor preprocessor;
    BCL_CHECK(preprocessor.pitch_position_scale == -0.99331875f);
    BCL_CHECK(preprocessor.pitch_position_offset == -0.08961275f);

    // 当前标定映射: 接收 = scale * 角度 + offset，发送取逆映射
    BCL_CHECK(bcl_test::nearlyEqual(preprocessor.pitchPositionFromRaw(0.5f), -0.586272125, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(preprocessor.pitchPositionToRaw(0.5f), -0.593578597, 1e-6));

    // 发送方向是接收映射的逆映射
    for (const float raw : {-0.7f, -0.2f, 0.1f, 0.6f}) {
        BCL_CHECK(bcl_test::nearlyEqual(
            preprocessor.pitchPositionToRaw(preprocessor.pitchPositionFromRaw(raw)), raw, 1e-6));
    }

    // 接收包映射: 位置与速度按 scale 映射，力矩方向与缩放保持不变
    com::mcu::ReceivePacket receive{};
    receive.pitch_position = 0.25f;
    receive.pitch_velocity = 2.0f;
    receive.pitch_torque = 0.5f;
    const com::mcu::ReceivePacket processed = preprocessor.processReceive(receive);
    BCL_CHECK(bcl_test::nearlyEqual(processed.pitch_position, -0.3379424375, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(processed.pitch_velocity, -1.9866375, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(processed.pitch_torque, -0.5 * 3.992 / 4.0, 1e-6));

    // 发送包映射: 位置取逆映射，速度按 scale 映射
    com::mcu::SendPacket send{};
    send.pitch_target_position = 0.25f;
    send.pitch_target_velocity = 2.0f;
    const com::mcu::SendPacket sent = preprocessor.processSend(send);
    BCL_CHECK(bcl_test::nearlyEqual(sent.pitch_target_position, -0.3418970497, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(sent.pitch_target_velocity, -2.013452379, 1e-6));

    // 用非 ±1 的尺度验证发送方向确实是逆映射（只靠默认值不足以区分"取逆"与"再取一次接收映射"）
    com::McuDataPreprocessor affine;
    affine.pitch_position_scale = -0.985f;
    affine.pitch_position_offset = -0.4321f;
    for (const float client_angle : {-0.8f, -0.1f, 0.2f}) {
        const float raw_angle = affine.pitchPositionToRaw(client_angle);
        BCL_CHECK(bcl_test::nearlyEqual(
            raw_angle,
            (client_angle - affine.pitch_position_offset) / affine.pitch_position_scale, 1e-6));
        BCL_CHECK(bcl_test::nearlyEqual(
            affine.pitchPositionFromRaw(raw_angle), client_angle, 1e-6));
    }
    com::mcu::SendPacket affine_send{};
    affine_send.pitch_target_position = -0.1f;
    affine_send.pitch_target_velocity = 0.3f;
    const com::mcu::SendPacket affine_sent = affine.processSend(affine_send);
    BCL_CHECK(bcl_test::nearlyEqual(
        affine_sent.pitch_target_position,
        (-0.1f - affine.pitch_position_offset) / affine.pitch_position_scale, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(
        affine_sent.pitch_target_velocity,
        0.3f / affine.pitch_position_scale, 1e-6));
    com::mcu::ReceivePacket affine_receive{};
    affine_receive.pitch_position = 0.5f;
    affine_receive.pitch_velocity = 0.3f;
    const com::mcu::ReceivePacket affine_processed = affine.processReceive(affine_receive);
    BCL_CHECK(bcl_test::nearlyEqual(
        affine_processed.pitch_position,
        affine.pitch_position_scale * 0.5f + affine.pitch_position_offset, 1e-6));
    BCL_CHECK(bcl_test::nearlyEqual(
        affine_processed.pitch_velocity, affine.pitch_position_scale * 0.3f, 1e-6));
}

}  // namespace

int main() {
    testPreprocessorDefaults();
    testCalibration();
    std::printf("所有 pitch 标定测试通过\n");
    return 0;
}
