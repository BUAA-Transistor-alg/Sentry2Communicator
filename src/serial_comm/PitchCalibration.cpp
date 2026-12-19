#include "serial_comm/PitchCalibration.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace bcl {
namespace serial_comm {

PitchCalibrator::PitchCalibrator(std::string mcu_port, std::string imu_port)
    : PitchCalibrator(Parameters{}, std::move(mcu_port), std::move(imu_port)) {}

PitchCalibrator::PitchCalibrator(const Parameters& parameters, std::string mcu_port, std::string imu_port)
    : parameters_(parameters)
    , serial_([this](const com::mcu::ReceivePacket& packet) { onMcuPacket(packet); },
              false, std::move(mcu_port))
    , imu_serial_([this](const com::imu::ReceivePacket& packet) { onImuPacket(packet); },
                  false, std::move(imu_port)) {
    // 全部成员构造完成后再启动接收线程，避免回调访问尚未构造的成员
    serial_.startWorker();
    imu_serial_.startWorker();
}

PitchCalibrator::~PitchCalibrator() {
    serial_.stopWorker();
    imu_serial_.stopWorker();
}

void PitchCalibrator::onMcuPacket(const com::mcu::ReceivePacket& packet) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_mcu_ = packet;
}

void PitchCalibrator::onImuPacket(const com::imu::ReceivePacket& packet) {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    latest_imu_ = packet;
}

std::string PitchCalibrator::mcuPortName() const { return serial_.portName(); }

std::string PitchCalibrator::imuPortName() const { return imu_serial_.portName(); }

void PitchCalibrator::sendCommand(float target) {
    com::mcu::SendPacket packet{};   // 帧头、协议版本与 data_size 由默认值给出
    packet.lens_heater_enable = 0;
    packet.shutter_release = 0;
    packet.fold_control = 0;
    packet.chassis_controllable = 1;   // 标定不接管底盘，保持电控控制
    packet.displacement_target_velocity_x = 0.0f;
    packet.displacement_target_velocity_y = 0.0f;
    packet.displacement_target_velocity_yaw = 0.0f;

    packet.yaw_big_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
    packet.yaw_big_target_position = 0.0;
    packet.yaw_big_target_velocity = 0.0f;
    packet.yaw_big_torque = 0.0f;

    packet.roll_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
    packet.roll_target_position = 0.0f;
    packet.roll_target_velocity = 0.0f;
    packet.roll_torque = 0.0f;

    packet.yaw_small_mode = com::mcu::AXIS_MODE_TORQUE_ONLY;
    packet.yaw_small_target_position = 0.0f;
    packet.yaw_small_target_velocity = 0.0f;
    packet.yaw_small_torque = 0.0f;

    // pitch 用位置模式指定位置，目标速度与力矩前馈都为 0
    packet.pitch_mode = com::mcu::AXIS_MODE_TORQUE_PLUS_PID;
    packet.pitch_target_position = target;
    packet.pitch_target_velocity = 0.0f;
    packet.pitch_torque = 0.0f;

    serial_.sendData(packet);
}

void PitchCalibrator::rampTo(float target) {
    if (!has_target_) {
        current_target_ = target;
        has_target_ = true;
        sendCommand(target);
        return;
    }

    const float start = current_target_;
    const int steps = std::max(
        1, static_cast<int>(std::lround(parameters_.ramp_seconds / parameters_.command_period_seconds)));
    const auto time_base = std::chrono::steady_clock::now();
    for (int i = 1; i <= steps; ++i) {
        const float alpha = static_cast<float>(i) / static_cast<float>(steps);
        sendCommand(start + (target - start) * alpha);
        const auto due = time_base + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(i * parameters_.command_period_seconds));
        std::this_thread::sleep_until(due);
    }
    current_target_ = target;
}

void PitchCalibrator::holdTarget(float target, double duration_seconds) {
    const int steps = std::max(
        1, static_cast<int>(std::lround(duration_seconds / parameters_.command_period_seconds)));
    const auto time_base = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i) {
        sendCommand(target);
        const auto due = time_base + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>((i + 1) * parameters_.command_period_seconds));
        std::this_thread::sleep_until(due);
    }
}

PitchCalibrator::Sample PitchCalibrator::sample(float target) {
    // 1) 目标之间用位置斜坡切换，避免直接阶跃；
    // 2) 到达目标后停稳等待，再读取反馈；
    // 3) 采样之后的等待期间继续以固定频率下发当前目标。
    rampTo(target);
    holdTarget(target, parameters_.settle_seconds);

    Sample result;
    result.target = target;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        result.raw_pitch = latest_mcu_.pitch_position;
    }
    {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        result.imu_pitch = latest_imu_.euler_pitch;
    }

    holdTarget(target, parameters_.post_sample_seconds);
    return result;
}

float PitchCalibrator::binarySearchTarget(float raw_target, float lo, float hi, float sign) {
    for (int i = 0; i < parameters_.search_iterations; ++i) {
        const float mid = 0.5f * (lo + hi);
        const float raw = sample(mid).raw_pitch;
        std::printf("    [%2d/%2d] 目标=%.6f 编码器=%.6f 期望=%.6f\n",
                    i + 1, parameters_.search_iterations,
                    static_cast<double>(mid), static_cast<double>(raw),
                    static_cast<double>(raw_target));
        if (sign * (raw - raw_target) < 0.0f) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5f * (lo + hi);
}

PitchCalibrator::Fit PitchCalibrator::fitLinear(const std::vector<Sample>& samples) {
    Fit fit;
    const std::size_t count = samples.size();
    if (count < 2) return fit;

    double sum_x = 0.0, sum_y = 0.0, sum_xx = 0.0, sum_xy = 0.0;
    for (const Sample& sample : samples) {
        const double x = sample.raw_pitch;
        const double y = sample.imu_pitch;
        sum_x += x;
        sum_y += y;
        sum_xx += x * x;
        sum_xy += x * y;
    }
    const double denominator = static_cast<double>(count) * sum_xx - sum_x * sum_x;
    if (std::fabs(denominator) < 1e-12) return fit;

    const double n = static_cast<double>(count);
    fit.slope = (n * sum_xy - sum_x * sum_y) / denominator;
    fit.intercept = (sum_y - fit.slope * sum_x) / n;

    const double mean_y = sum_y / n;
    double residual = 0.0, total = 0.0;
    for (const Sample& sample : samples) {
        const double predicted = fit.slope * sample.raw_pitch + fit.intercept;
        const double error = sample.imu_pitch - predicted;
        residual += error * error;
        total += (sample.imu_pitch - mean_y) * (sample.imu_pitch - mean_y);
    }
    fit.r_squared = (total > 1e-12) ? 1.0 - residual / total : 1.0;
    return fit;
}

PitchCalibrator::Result PitchCalibrator::run() {
    std::printf("\n========== 第一步: 测量两端点 ==========\n");
    const Sample start = sample(parameters_.target_min);
    const Sample end = sample(parameters_.target_max);
    std::printf("  下限目标 %.6f → 编码器 %.6f，IMU %.6f\n",
                static_cast<double>(parameters_.target_min),
                static_cast<double>(start.raw_pitch), start.imu_pitch);
    std::printf("  上限目标 %.6f → 编码器 %.6f，IMU %.6f\n",
                static_cast<double>(parameters_.target_max),
                static_cast<double>(end.raw_pitch), end.imu_pitch);

    const float sign = (end.raw_pitch > start.raw_pitch) ? 1.0f : -1.0f;
    const float raw_center = 0.5f * (start.raw_pitch + end.raw_pitch);
    std::printf("  编码器角度范围 [%.6f, %.6f]，%s\n",
                static_cast<double>(std::min(start.raw_pitch, end.raw_pitch)),
                static_cast<double>(std::max(start.raw_pitch, end.raw_pitch)),
                (sign > 0.0f) ? "目标增大时编码器角度增大" : "目标增大时编码器角度减小");

    std::printf("\n========== 第二步: 二分查找编码器中心 ==========\n");
    const float target_center = binarySearchTarget(raw_center, parameters_.target_min,
                                                   parameters_.target_max, sign);
    std::printf("  编码器中心 %.6f 对应目标 %.6f\n",
                static_cast<double>(raw_center), static_cast<double>(target_center));

    const float raw_low = std::min(start.raw_pitch, end.raw_pitch);
    const float raw_high = std::max(start.raw_pitch, end.raw_pitch);
    const float raw_01 = raw_low + 0.1f * (raw_high - raw_low);
    const float raw_09 = raw_low + 0.9f * (raw_high - raw_low);

    std::printf("\n========== 第三步: 查找 0.1 / 0.9 分位 ==========\n");
    std::printf("  编码器 0.1 分位 %.6f，0.9 分位 %.6f\n",
                static_cast<double>(raw_01), static_cast<double>(raw_09));
    float target_01 = 0.0f;
    float target_09 = 0.0f;
    if (start.raw_pitch < end.raw_pitch) {
        target_01 = binarySearchTarget(raw_01, parameters_.target_min, target_center, sign);
        target_09 = binarySearchTarget(raw_09, target_center, parameters_.target_max, sign);
    } else {
        target_01 = binarySearchTarget(raw_01, target_center, parameters_.target_max, sign);
        target_09 = binarySearchTarget(raw_09, parameters_.target_min, target_center, sign);
    }
    std::printf("  0.1 分位对应目标 %.6f，0.9 分位对应目标 %.6f\n",
                static_cast<double>(target_01), static_cast<double>(target_09));

    std::printf("\n========== 第四步: 交替采样 ==========\n");
    const float target_lo = std::min(target_01, target_09);
    const float target_hi = std::max(target_01, target_09);
    std::printf("  采样目标区间 [%.6f, %.6f]\n",
                static_cast<double>(target_lo), static_cast<double>(target_hi));

    // 从两端向中间交替取值，避免单向漂移引入系统误差
    const float last_index = static_cast<float>(std::max(1, parameters_.fit_points - 1));
    std::vector<float> target_order;
    target_order.reserve(static_cast<std::size_t>(parameters_.fit_points));
    {
        int lo = 0;
        int hi = parameters_.fit_points - 1;
        while (lo <= hi) {
            target_order.push_back(lerp(target_lo, target_hi, static_cast<float>(lo) / last_index));
            ++lo;
            if (lo > hi) break;
            target_order.push_back(lerp(target_lo, target_hi, static_cast<float>(hi) / last_index));
            --hi;
        }
    }

    std::vector<Sample> samples;
    samples.reserve(target_order.size());
    for (std::size_t i = 0; i < target_order.size(); ++i) {
        const Sample point = sample(target_order[i]);
        samples.push_back(point);
        std::printf("  [%2zu/%2zu] 目标=%.6f 编码器=%.6f IMU=%.6f\n",
                    i + 1, target_order.size(),
                    static_cast<double>(point.target),
                    static_cast<double>(point.raw_pitch), point.imu_pitch);
    }

    Result result;
    result.samples = samples;
    result.raw_start = start.raw_pitch;
    result.raw_end = end.raw_pitch;
    result.raw_center = raw_center;
    result.target_center = target_center;
    result.receive_fit = fitLinear(samples);
    return result;
}

}  // namespace serial_comm
}  // namespace bcl
