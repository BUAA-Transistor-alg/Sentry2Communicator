// SerialCommServer.hpp — 串口通信服务端
//
// 职责:
//   · 维护"要发送给串口的数据"（拍摄控制 + 四个轴 + 云台收拢与底盘位移）与"串口收到的最新数据"
//     （电控包、IMU 包），以及相机检测/跟踪控制写入的互通信内容与服务端时间戳
//   · 以 kSendRateHz（300Hz）为周期组装 com::mcu::SendPacket 发给电控，
//     同时把一份完整快照（AllInfo）发布到共享内存供客户端读取
//   · 通过 IPC 服务端接收相机检测写入与跟踪控制写入，写入范围由两种写入结构体区分
//   · 相机检测写入超时保底: 构造后尚未收到相机检测写入、或连续 vision_timeout_seconds
//     （默认 kVisionTimeoutSeconds，1s）未收到相机检测写入时，把实际发送给电控的包与
//     发布快照中的 send_data 都换成保底控制量——大 yaw 与 roll 轴
//     AXIS_MODE_TORQUE_ONLY，小 yaw 与 pitch 轴 AXIS_MODE_TORQUE_PLUS_PID，
//     四轴目标位置、目标速度、力矩全为 0，lens_heater_enable 与 shutter_release 为 0；
//     云台收拢与底盘位移属于跟踪控制写入范围，不受影响
//
// 频率保持方式与参考工程 TorqueControllerForBigSmallYaw_v2 一致:
//   每轮重新取 now() 作为起点再 sleep_until(start + 周期)，误差不跨轮累积；
//   每轮固定的唤醒过冲使实际频率约 486Hz，参考工程采用同样方式，不额外补偿。
#pragma once

#include "Communications.hpp"
#include "common/FrameRateCounter.h"
#include "ipc/IpcServer.hpp"
#include "serial_comm/SerialCommTypes.hpp"
#include "McuDataPreprocessor.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace bcl {
namespace serial_comm {

// 相机检测写入超时阈值默认值（秒）: 初始或连续该时长未收到相机检测写入时发送保底控制量
constexpr double kVisionTimeoutSeconds = 1.0;

class SerialCommServer {
public:
    struct Config {
        std::string shm_name = kDefaultShmName;   // 共享内存名字（以 / 开头）
        std::string mcu_port;                     // 空串: 按 USB iProduct 筛选
        std::string imu_port;                     // 空串: 按 USB iProduct 筛选
        double send_rate_hz = kSendRateHz;        // 向串口发送与发布快照的频率
        double vision_timeout_seconds = kVisionTimeoutSeconds;  // 相机检测写入超时阈值（秒）
    };

    static Config defaultConfig() { return Config{}; }

    explicit SerialCommServer(const Config& config = defaultConfig());
    ~SerialCommServer();

    SerialCommServer(const SerialCommServer&) = delete;
    SerialCommServer& operator=(const SerialCommServer&) = delete;

    void start();   // 启动 IPC 请求线程与 300Hz 发送线程
    void stop();    // 停止发送线程与 IPC 请求线程并置 IPC 为停止态；串口接收线程随对象析构停止
    bool failed() const { return send_failed_.load(std::memory_order_acquire); }

private:
    // 服务端维护的全部状态，统一由 state_mutex_ 保护
    struct Maintained {
        SerialSendData          send_data{};
        com::mcu::ReceivePacket mcu_packet{};
        com::imu::ReceivePacket imu_packet{};
        VisToNav                vis_to_nav{};
        NavToVision             nav_to_vision{};
        double last_mcu_receive_time = 0.0;
        double last_imu_receive_time = 0.0;
        double last_vision_write_time = 0.0;
        bool   has_vision_write = false;   // 是否至少收到过一次相机检测写入（初始无写入时按超时处理）
        double last_nav_write_time = 0.0;
    };

    void onMcuReceive(const com::mcu::ReceivePacket& packet);
    void onImuReceive(const com::imu::ReceivePacket& packet);
    void onVisWrite(const VisWrite& write);
    void onNavWrite(const NavWrite& write);
    void sendLoop();

    std::mutex state_mutex_;
    Maintained state_;
    double send_rate_hz_;
    double vision_timeout_seconds_;
    FrameRateCounter send_fps_counter_{300};   // sendLoop 实际帧率（300 帧滑动窗口，300Hz 下约 1s）

    ipc::IpcServer ipc_server_;
    com::McuCommunication mcu_serial_;
    com::ImuCommunication imu_serial_;

    std::thread send_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> send_failed_{false};   // 发送线程异常退出标志

    com::McuDataPreprocessor mcu_data_preprocessor;
};

}  // namespace serial_comm
}  // namespace bcl
