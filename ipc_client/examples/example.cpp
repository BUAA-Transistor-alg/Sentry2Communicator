// ipc_client/examples/example.cpp — SerialCommClient 使用示例
//
// 串口通信服务端在主工程里（bcl::serial_comm::SerialCommServer），按 300Hz 收发串口并
// 发布完整快照。本示例演示客户端相机检测部分与跟踪控制部分的读取与写入；服务端未启动时
// 所有调用返回 false，程序照常结束。
#include "SerialCommClient.hpp"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>

namespace {

using bcl::serial_comm::AllInfo;
using bcl::serial_comm::NavWrite;
using bcl::serial_comm::SerialCommClient;
using bcl::serial_comm::TrackingMode;
using bcl::serial_comm::VisWrite;

// 相机检测写入: 拍摄控制、四个轴的控制部分、相机检测向跟踪控制通信
VisWrite makeVisWrite(int iteration) {
    VisWrite write{};
    write.serial.capture_control.lens_heater_enable = 1;
    write.serial.capture_control.shutter_release = (iteration % 10 == 0) ? 1 : 0;

    write.serial.axes.yaw_big_mode = bcl::com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    write.serial.axes.yaw_big_target_position = 0.01 * static_cast<double>(iteration);
    write.serial.axes.yaw_big_target_velocity = 0.0f;
    write.serial.axes.yaw_big_torque = 0.0f;
    write.serial.axes.roll_mode = bcl::com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    write.serial.axes.roll_target_position = 0.0f;
    write.serial.axes.roll_target_velocity = 0.0f;
    write.serial.axes.roll_torque = 0.0f;
    write.serial.axes.yaw_small_mode = bcl::com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    write.serial.axes.yaw_small_target_position = 0.0f;
    write.serial.axes.yaw_small_target_velocity = 0.0f;
    write.serial.axes.yaw_small_torque = 0.0f;
    write.serial.axes.pitch_mode = bcl::com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    write.serial.axes.pitch_target_position = 0.0f;
    write.serial.axes.pitch_target_velocity = 0.0f;
    write.serial.axes.pitch_torque = 0.0f;

    for (uint32_t i = 0; i < bcl::serial_comm::kTargetCount; ++i) {
        bcl::serial_comm::TargetInfo& target = write.vision_to_nav.targets[i];
        target.recognized = (i == 0) ? 1 : 0;
        target.bird_x = static_cast<float>(i) + 0.5f;
        target.bird_y = -1.0f - static_cast<float>(i);
        target.bird_z = 0.25f;
    }
    write.vision_to_nav.tracking_state = static_cast<uint8_t>(iteration % 4);
    write.vision_to_nav.target_id = 0;
    return write;
}

// 跟踪控制写入: 云台收拢与底盘位移、跟踪控制向相机检测通信
NavWrite makeNavWrite(int iteration) {
    NavWrite write{};
    write.serial.platform_drive.fold_control = 0;
    write.serial.platform_drive.displacement_target_velocity_x =
        0.1f * static_cast<float>(iteration % 5);
    write.serial.platform_drive.displacement_target_velocity_y = -0.05f;
    write.serial.platform_drive.displacement_target_velocity_yaw = 0.1f;

    write.nav_to_vision.tracking_mode = TrackingMode::kSingleBird;
    write.nav_to_vision.suggested_target_id = 1;
    write.nav_to_vision.current_velocity[0] = 0.1f;
    write.nav_to_vision.current_velocity[1] = -0.2f;
    write.nav_to_vision.current_velocity[2] = 0.0f;
    write.nav_to_vision.current_position[0] = 1.0f;
    write.nav_to_vision.current_position[1] = 2.0f;
    write.nav_to_vision.current_position[2] = 0.0f;
    write.nav_to_vision.orientation_quaternion[0] = 1.0f;
    write.nav_to_vision.orientation_quaternion[1] = 0.0f;
    write.nav_to_vision.orientation_quaternion[2] = 0.0f;
    write.nav_to_vision.orientation_quaternion[3] = 0.0f;
    for (uint32_t i = 0; i < bcl::serial_comm::kPredictionPointCount; ++i) {
        bcl::serial_comm::PredictedState& point = write.nav_to_vision.predicted[i];
        point.position[0] = 1.0f + 0.1f * static_cast<float>(i);
        point.position[1] = 2.0f;
        point.position[2] = 0.0f;
        point.velocity[0] = 0.1f;
        point.velocity[1] = 0.0f;
        point.velocity[2] = 0.0f;
    }
    write.nav_to_vision.suggested_big_yaw = 0.5f;
    write.nav_to_vision.request_big_yaw_change = 0;
    return write;
}

void printInfo(const AllInfo& info) {
    const AllInfo& data = info;
    std::printf("  send: heater=%u shutter=%u fold=0x%02X yaw_big=%.3f pitch=%.3f\n",
                data.send_data.capture_control.lens_heater_enable,
                data.send_data.capture_control.shutter_release,
                data.send_data.platform_drive.fold_control,
                data.send_data.axes.yaw_big_target_position,
                static_cast<double>(data.send_data.axes.pitch_target_position));
    std::printf("  send: vx=%.3f vy=%.3f wz=%.3f\n",
                static_cast<double>(data.send_data.platform_drive.displacement_target_velocity_x),
                static_cast<double>(data.send_data.platform_drive.displacement_target_velocity_y),
                static_cast<double>(data.send_data.platform_drive.displacement_target_velocity_yaw));
    std::printf("  mcu: mark=%u pitch=%.3f | imu: dt=%u\n",
                data.mcu_data.mark,
                static_cast<double>(data.mcu_data.pitch_position),
                data.imu_data.dt_one_tenth_ms);
    std::printf("  vis_to_nav[0]: recognized=%u bird=(%.2f, %.2f, %.2f) state=%u target=%u\n",
                data.vis_to_nav.targets[0].recognized,
                static_cast<double>(data.vis_to_nav.targets[0].bird_x),
                static_cast<double>(data.vis_to_nav.targets[0].bird_y),
                static_cast<double>(data.vis_to_nav.targets[0].bird_z),
                data.vis_to_nav.tracking_state,
                data.vis_to_nav.target_id);
    std::printf("  nav_to_vision: mode=%u suggested=%u big_yaw=%.3f strong=%u\n",
                static_cast<unsigned>(data.nav_to_vision.tracking_mode),
                data.nav_to_vision.suggested_target_id,
                static_cast<double>(data.nav_to_vision.suggested_big_yaw),
                data.nav_to_vision.request_big_yaw_change);
    std::printf("  server: now=%.3f rate=%.1fHz mcu=%.3f imu=%.3f vis=%.3f nav=%.3f\n",
                data.server_info.timestamp,
                data.server_info.send_rate_hz,
                data.server_info.last_mcu_receive_time,
                data.server_info.last_imu_receive_time,
                data.server_info.last_vision_write_time,
                data.server_info.last_nav_write_time);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string name = argc > 1 ? argv[1] : bcl::serial_comm::kDefaultShmName;
    SerialCommClient client(name);

    for (int i = 0; i < 20; ++i) {
        // 相机检测部分: 写拍摄控制、四个轴与相机检测向跟踪控制通信
        if (!client.vis_write(makeVisWrite(i))) {
            std::printf("[example] 相机检测写入失败（串口通信服务端未就绪）\n");
        }
        // 跟踪控制部分: 写云台收拢与底盘位移与跟踪控制向相机检测通信
        if (!client.nav_write(makeNavWrite(i))) {
            std::printf("[example] 跟踪控制写入失败（串口通信服务端未就绪）\n");
        }

        // 两部分读取同一份完整快照
        AllInfo info{};
        if (client.vis_get_all_info(info)) {
            std::printf("[example] 相机检测读取（第 %d 次）\n", i);
            printInfo(info);
        }
        if (client.nav_get_all_info(info)) {
            std::printf("[example] 跟踪控制读取（第 %d 次）\n", i);
            printInfo(info);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return 0;
}
