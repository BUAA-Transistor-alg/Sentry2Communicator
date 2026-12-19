// tools/pitch_calibration.cpp — pitch 轴位置映射标定程序
//
// 直接使用串口通信器打开电控与 IMU 串口，收发原始协议包：读到的电控编码器角度与
// IMU 欧拉角都未经 McuDataPreprocessor 处理。运行前必须停止串口通信服务端
// （bcl_serial_comm_server）与相机检测程序，串口由本程序独占。
//
// 程序以位置模式指定 pitch 目标，按斜坡 + 停稳方式采样，拟合接收映射，并把结果
// 打印成可直接替换 McuDataPreprocessor 默认值的片段；发送方向使用接收映射的逆映射。
// 采样参数内嵌在 include/serial_comm/PitchCalibration.hpp 的 Parameters 默认值里。
//
// 运行: ./build/bcl_pitch_calibration [--mcu-port <设备节点>] [--imu-port <设备节点>]
//       默认按 USB iProduct 筛选串口；给出设备节点时跳过筛选直接打开。
//
// 运行前提:
//   · 串口通信服务端与相机检测程序已停止
//   · 云台控制权在上位机
//   · 目标范围对应的实际位置在机械限位以内
#include "serial_comm/PitchCalibration.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    std::string mcu_port;
    std::string imu_port;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--mcu-port") == 0 && i + 1 < argc) {
            mcu_port = argv[++i];
        } else if (std::strcmp(argv[i], "--imu-port") == 0 && i + 1 < argc) {
            imu_port = argv[++i];
        } else {
            std::fprintf(stderr, "无法识别的参数: %s\n", argv[i]);
            std::fprintf(stderr, "用法: %s [--mcu-port <设备节点>] [--imu-port <设备节点>]\n",
                         argv[0]);
            return 1;
        }
    }

    const bcl::serial_comm::PitchCalibrator::Parameters parameters{};
    std::printf("pitch 轴位置映射标定程序\n");
    std::printf("  目标范围: [%.6f, %.6f] rad\n",
                static_cast<double>(parameters.target_min),
                static_cast<double>(parameters.target_max));
    std::printf("  拟合采样点数: %d，二分查找迭代次数: %d\n",
                parameters.fit_points, parameters.search_iterations);
    std::printf("  目标间斜坡: %.3f s，到达后停稳: %.3f s，采样后等待: %.3f s\n",
                parameters.ramp_seconds, parameters.settle_seconds,
                parameters.post_sample_seconds);
    std::printf("  指令下发周期: %.3f s\n", parameters.command_period_seconds);

    bcl::serial_comm::PitchCalibrator calibrator(parameters, mcu_port, imu_port);
    const std::string selected_mcu = calibrator.mcuPortName();
    const std::string selected_imu = calibrator.imuPortName();
    std::printf("  电控串口: %s\n", selected_mcu.empty() ? "<未选中>" : selected_mcu.c_str());
    std::printf("  IMU 串口: %s\n", selected_imu.empty() ? "<未选中>" : selected_imu.c_str());

    const bcl::serial_comm::PitchCalibrator::Result result = calibrator.run();
    const bcl::serial_comm::PitchCalibrator::Fit& fit = result.receive_fit;

    std::printf("\n========== 拟合结果 ==========\n");
    std::printf("  接收映射（编码器原始角度 → 客户端 pitch 角度）:\n");
    std::printf("    斜率     : %.6f\n", fit.slope);
    std::printf("    截距     : %.6f\n", fit.intercept);
    std::printf("    R²       : %.6f\n", fit.r_squared);
    std::printf("    拟合公式 : 客户端角度 = %.6f * 编码器角度 %+.6f\n",
                fit.slope, fit.intercept);
    std::printf("  编码器角度范围: [%.6f, %.6f] rad\n",
                static_cast<double>(std::min(result.raw_start, result.raw_end)),
                static_cast<double>(std::max(result.raw_start, result.raw_end)));
    std::printf("  发送方向取接收映射的逆映射，无需单独标定。\n");

    std::printf("\n========== McuDataPreprocessor 默认值替换片段 ==========\n");
    std::printf("以下两行替换 include/com/McuDataPreprocessor.h 中对应成员的初始值:\n\n");
    std::printf("    float pitch_position_scale  = %.6ff;\n",
                static_cast<double>(static_cast<float>(fit.slope)));
    std::printf("    float pitch_position_offset = %.6ff;\n",
                static_cast<double>(static_cast<float>(fit.intercept)));
    std::printf("\n标定完成。\n");
    return 0;
}
