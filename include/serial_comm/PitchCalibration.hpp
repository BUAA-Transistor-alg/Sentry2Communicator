// PitchCalibration.hpp — pitch 轴位置映射标定（直接使用串口通信器）
//
// 标定对象是 McuDataPreprocessor 的 pitch 位置接收映射：
//     客户端 pitch 角度 = pitch_position_scale * 编码器原始角度 + pitch_position_offset
// 发送方向使用接收映射的逆映射，因此只需要测定接收映射：位置 PID 没有积分项与
// 重力补偿，按发送方向直接标定会把稳态误差算进映射。
//
// 标定直接使用串口通信器（McuCommunication / ImuCommunication）收发协议包，
// 不经过 SerialCommServer 与 McuDataPreprocessor，读到的就是电控编码器原始角度与
// IMU 原始欧拉角。运行前必须停止 bcl_serial_comm_server（串口独占）与相机检测程序。
//
// 流程参考 TorqueController/src/pitch_calibration.cpp：
//   · 以 AXIS_MODE_TORQUE_PLUS_PID、目标速度与力矩前馈为 0 指定位置
//   · 两端点 → 二分查编码器中心 → 二分查 0.1 / 0.9 分位 → 区间内交替采样
//   · 对（编码器原始角度, IMU pitch）做线性拟合
// 目标之间用线性斜坡切换，到达后停稳再采样，采样之后继续以固定频率重发当前目标；
// 0.1 / 0.9 分位用于剔除行程端点附近的非线性与噪声。
//
// 采样参数以 Parameters 的类内初始值内嵌在这里，运行时不从任何客户端传入。
// 运行期间除 pitch 外的三个轴都置为仅力矩模式且力矩为 0，拍摄控制关闭，底盘控制权
// 交给电控。
//
// 运行前提:
//   · 串口通信服务端（bcl_serial_comm_server）与相机检测程序都已停止，串口由本程序独占
//   · 云台控制权已交给上位机
//   · 目标范围对应的实际位置必须落在机械限位以内。Parameters 的默认范围按
//     -25°~+10° 的 pitch 限位留余量取，但标定前客户端帧与实际角度之间仍有偏差，
//     不能直接把默认值当作安全范围，部署前要核实
#pragma once

#include "Communications.hpp"

#include <mutex>
#include <string>
#include <vector>

namespace bcl {
namespace serial_comm {

class PitchCalibrator {
public:
    // 采样参数（程序使用这里的默认值；测试可以传入更短的斜坡与更少的采样点）
    struct Parameters {
        // 客户端帧 pitch 目标范围（rad）。运行前确认对应的实际位置在机械限位以内。
        float  target_min = -1.0f; // -0.35f;   // 约 -20°
        float  target_max = 1.0f; // 0.05f;   // 约  2.9°
        int    fit_points = 20;              // 拟合采样点数
        int    search_iterations = 8;        // 二分查找迭代次数
        double ramp_seconds = 1.0;           // 目标之间的线性斜坡时间
        double settle_seconds = 2.0;         // 到达目标后的停稳等待
        double post_sample_seconds = 0.5;    // 采样后的等待（期间继续下发当前目标）
        double command_period_seconds = 0.01;  // 指令下发周期（100 Hz）
    };

    struct Sample {
        float  target = 0.0f;      // 下发的 pitch 目标（rad）
        float  raw_pitch = 0.0f;   // 电控编码器原始角度（rad）
        double imu_pitch = 0.0;    // 头部 IMU 的欧拉角 pitch（rad）
    };

    struct Fit {
        double slope = 0.0;
        double intercept = 0.0;
        double r_squared = 0.0;
    };

    struct Result {
        Fit                 receive_fit;   // 接收映射: imu_pitch = slope * raw_pitch + intercept
        std::vector<Sample> samples;       // 用于拟合的采样点
        float               raw_start = 0.0f;   // target_min 对应的编码器角度
        float               raw_end = 0.0f;     // target_max 对应的编码器角度
        float               raw_center = 0.0f;  // 两端点的编码器角度中点
        float               target_center = 0.0f;  // 编码器中点对应的目标
    };

    // 使用内嵌的默认采样参数；端口为空串时按 USB iProduct 筛选
    explicit PitchCalibrator(std::string mcu_port = {}, std::string imu_port = {});
    PitchCalibrator(const Parameters& parameters, std::string mcu_port, std::string imu_port);
    ~PitchCalibrator();

    PitchCalibrator(const PitchCalibrator&) = delete;
    PitchCalibrator& operator=(const PitchCalibrator&) = delete;

    // 执行全部步骤并返回拟合结果
    Result run();

    // 实际选中的串口设备节点，未选中为空串
    std::string mcuPortName() const;
    std::string imuPortName() const;

private:
    void    onMcuPacket(const com::mcu::ReceivePacket& packet);
    void    onImuPacket(const com::imu::ReceivePacket& packet);
    void    sendCommand(float target);
    void    rampTo(float target);
    void    holdTarget(float target, double duration_seconds);
    Sample  sample(float target);
    float   binarySearchTarget(float raw_target, float lo, float hi, float sign);
    static Fit fitLinear(const std::vector<Sample>& samples);
    static float lerp(float a, float b, float t) { return a + t * (b - a); }

    Parameters parameters_;

    // 反馈缓存：串口接收线程写入，采样侧读取
    std::mutex              data_mutex_;
    com::mcu::ReceivePacket latest_mcu_{};
    std::mutex              imu_mutex_;
    com::imu::ReceivePacket latest_imu_{};

    float current_target_ = 0.0f;   // 上一次下发的目标
    bool  has_target_ = false;      // 是否已有上一目标（首次移动不做斜坡）

    // 串口对象最后声明：接收线程先停止，再析构互斥量与缓存
    com::McuCommunication serial_;
    com::ImuCommunication imu_serial_;
};

}  // namespace serial_comm
}  // namespace bcl
