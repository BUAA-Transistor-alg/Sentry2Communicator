// SerialCommProtocol.hpp — 串口协议包定义（MCU 电控包与 IMU 包）
//
// 内容由串口通信服务端（主工程）与串口通信客户端（本工程）共用；
// 数据段与字段偏移的编译期检查在本文件末尾。
#pragma once
#include <cstdint>
#include <cstddef>

namespace bcl {
namespace com {

// ============================================================================
// MCU（电控）通信协议 —— 帧格式: [前导 3B][data_size 1B][payload data_size B][CRC8 1B]
// 前导: 0x42 0x52 0x05
//
// 设计要点:
//   - 四个关节（大 yaw、roll、小 yaw、pitch）各自独立的模式位、目标位置、目标速度、力矩
//   - 位置: 大 yaw 为 double（多圈连续语义，不限位），其余为 float（关节系弧度）
//   - 模式位: 1 = 仅力矩、2 = 力矩 + 内环；其余任何取值（含 0）一律视为**非法模式**
//     ⇒ 力矩按 0 处理（保守，见电控端实现）
//   - 云台收拢控制位（uint8_t，1 收拢 / 2 展开）与底盘位移目标速度（x、y、yaw）
//     由拍摄车承载平台通道下发
//   - 云台控制权（uint8_t，接收包）：1 全部电控控制、2 交由上位机控制
//   - 关节位置与力矩的标定映射由上位机 McuDataPreprocessor 负责:
//     大 yaw / pitch 的方向翻转、pitch 与小 yaw 的位置偏置、四轴力矩缩放；
//     yaw 轴的角度换算（编码器计数 → 弧度、多圈累计）由电控完成
//   - 接收包携带四个关节的位置、速度、实际使用的控制力矩与电机温度，
//     并携带对焦距离、底盘 IMU 的原有单轴字段、完整三轴角速度与姿态四元数，
//     以及一段保留遥测数据（不参与控制）
//   - **反馈通道的更新率并不一致**:
//       * 小 yaw / roll / pitch 编码器（MCU1 直控）: 每帧都是新值（实时可信）
//       * 大 yaw 反馈、底盘 IMU（MCU2）: **更新率低且间隔不规则**；两次更新之间
//         MCU1 会**重复发送上一次的值**（值被保持），上层需自行识别新样本。
// ============================================================================
namespace mcu {

// 帧同步前导字节数（frame_header1 + frame_header2 + protocol_version）
constexpr size_t PREAMBLE_SIZE = 3;

// 协议版本
constexpr uint8_t PROTOCOL_VERSION = 0x05;

// ── 关节控制模式 ──
enum AxisMode : uint8_t {
    AXIS_MODE_TORQUE_ONLY     = 1, // 仅力矩: 电控直接施加 *_torque
    AXIS_MODE_TORQUE_PLUS_PID = 2, // 力矩 + 位置/速度内环: τ = kp(θ*−θ) + kd(ω*−ω) + *_torque
};

#pragma pack(push, 1)
struct SendPacket
{
    uint8_t frame_header1 = 0x42;
    uint8_t frame_header2 = 0x52;
    uint8_t protocol_version = PROTOCOL_VERSION;
    uint8_t data_size = 72;             // 1+1 + 1+1+4+4+4 + (1+8+4+4) + 3×(1+4+4+4)
    // ── 拍摄控制 ──
    uint8_t lens_heater_enable;         // 镜头加热开关
    uint8_t shutter_release;            // 快门触发
    // ── 云台收拢与底盘位移 ──
    uint8_t fold_control;                       // 云台收拢控制位：1 收拢 / 2 展开
    uint8_t chassis_controllable;       // 底盘控制权：1 全部电控控制 / 2 交由上位机控制
    float   displacement_target_velocity_x;     // 底盘位移目标速度 x（m/s）
    float   displacement_target_velocity_y;     // 底盘位移目标速度 y（m/s）
    float   displacement_target_velocity_yaw;   // 底盘位移目标角速度 yaw（rad/s）

    // ── 大 yaw ──
    uint8_t yaw_big_mode{AXIS_MODE_TORQUE_PLUS_PID};
    double  yaw_big_target_position;    // rad，多圈连续
    float   yaw_big_target_velocity;    // rad/s
    float   yaw_big_torque;             // N·m（前馈/纯力矩）
    // ── roll ──
    uint8_t roll_mode{AXIS_MODE_TORQUE_PLUS_PID};
    float   roll_target_position;       // rad
    float   roll_target_velocity;       // rad/s
    float   roll_torque;                // N·m
    // ── 小 yaw ──
    uint8_t yaw_small_mode{AXIS_MODE_TORQUE_PLUS_PID};
    float   yaw_small_target_position;  // rad
    float   yaw_small_target_velocity;  // rad/s
    float   yaw_small_torque;           // N·m
    // ── pitch ──
    uint8_t pitch_mode{AXIS_MODE_TORQUE_PLUS_PID};
    float   pitch_target_position;      // rad
    float   pitch_target_velocity;      // rad/s
    float   pitch_torque;               // N·m
    uint8_t crc8;
};

struct ReceivePacket
{
    uint8_t frame_header1 = 0x42;
    uint8_t frame_header2 = 0x52;
    uint8_t protocol_version = PROTOCOL_VERSION;
    uint8_t data_size = 238;
    // ── 对焦距离 ──
    float   focus_distance;             // 对焦距离（m）
    // ── 四个关节：位置 / 速度 / 实际使用的控制力矩 / 电机温度 ──
    double  yaw_big_position;           // rad，多圈连续
    float   yaw_big_velocity;           // rad/s
    float   yaw_big_torque;             // N·m（实际使用的控制力矩）
    uint8_t yaw_big_temperature;        // ℃
    float   roll_position;              // rad
    float   roll_velocity;              // rad/s
    float   roll_torque;                // N·m
    uint8_t roll_temperature;           // ℃
    float   yaw_small_position;         // rad
    float   yaw_small_velocity;         // rad/s
    float   yaw_small_torque;           // N·m
    uint8_t yaw_small_temperature;      // ℃
    float   pitch_position;             // rad
    float   pitch_velocity;             // rad/s
    float   pitch_torque;               // N·m
    uint8_t pitch_temperature;          // ℃
    // ── 底盘 IMU 原有单轴字段 ──
    float   chassis_imu_yaw;            // rad，原有 yaw
    float   chassis_imu_omega;          // rad/s，原有 yaw 角速度
    // ── 底盘 IMU 完整数据（暂不参与控制）──
    float   chassis_imu_omega_x;        // rad/s，底盘本体系 x 轴角速度
    float   chassis_imu_omega_y;        // rad/s，底盘本体系 y 轴角速度
    float   chassis_imu_omega_z;        // rad/s，底盘本体系 z 轴角速度
    float   chassis_imu_quaternion_w;   // 姿态四元数 (w, x, y, z)，世界系
    float   chassis_imu_quaternion_x;
    float   chassis_imu_quaternion_y;
    float   chassis_imu_quaternion_z;
    // ── 状态 ──
    uint8_t mark;                       // 递增标志位
    uint8_t color;                      // 颜色标记
    uint8_t tracking_switch;            // 电控跟踪开关
    uint8_t gimbal_controllable;        // 云台控制权：1 全部电控控制 / 2 交由上位机控制
    // ── 保留遥测数据段（138 字节，不参与控制）──
    uint8_t reserved_telemetry[138];
    uint8_t crc8;
};
#pragma pack(pop)

// 编译期一致性检查（payload 长度必须与 data_size 一致）
static_assert(sizeof(SendPacket) == 3 + 1 + 72 + 1,
              "SendPacket 布局与 data_size 不一致");
static_assert(sizeof(ReceivePacket) == 3 + 1 + 238 + 1,
              "ReceivePacket 布局与 data_size 不一致");

// 发送包关键字段偏移（电控侧应逐字段核对，避免静默错位）
static_assert(offsetof(SendPacket, lens_heater_enable) == 4, "偏移变化");
static_assert(offsetof(SendPacket, fold_control) == 6, "偏移变化");
static_assert(offsetof(SendPacket, chassis_controllable) == 7, "偏移变化");
static_assert(offsetof(SendPacket, displacement_target_velocity_x) == 8, "偏移变化");
static_assert(offsetof(SendPacket, displacement_target_velocity_y) == 12, "偏移变化");
static_assert(offsetof(SendPacket, displacement_target_velocity_yaw) == 16, "偏移变化");
static_assert(offsetof(SendPacket, yaw_big_mode) == 20, "偏移变化");
static_assert(offsetof(SendPacket, yaw_big_target_position) == 21, "偏移变化");
static_assert(offsetof(SendPacket, roll_mode) == 37, "偏移变化");
static_assert(offsetof(SendPacket, yaw_small_mode) == 50, "偏移变化");
static_assert(offsetof(SendPacket, pitch_mode) == 63, "偏移变化");
static_assert(offsetof(SendPacket, crc8) == 76, "偏移变化");

// 接收包关键字段偏移（电控侧应逐字段核对，避免静默错位）
static_assert(offsetof(ReceivePacket, focus_distance) == 4, "偏移变化");
static_assert(offsetof(ReceivePacket, yaw_big_position) == 8, "偏移变化");
static_assert(offsetof(ReceivePacket, yaw_big_temperature) == 24, "偏移变化");
static_assert(offsetof(ReceivePacket, roll_position) == 25, "偏移变化");
static_assert(offsetof(ReceivePacket, yaw_small_position) == 38, "偏移变化");
static_assert(offsetof(ReceivePacket, pitch_position) == 51, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_yaw) == 64, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_omega) == 68, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_omega_x) == 72, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_omega_y) == 76, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_omega_z) == 80, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_quaternion_w) == 84, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_quaternion_x) == 88, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_quaternion_y) == 92, "偏移变化");
static_assert(offsetof(ReceivePacket, chassis_imu_quaternion_z) == 96, "偏移变化");
static_assert(offsetof(ReceivePacket, mark) == 100, "偏移变化");
static_assert(offsetof(ReceivePacket, tracking_switch) == 102, "偏移变化");
static_assert(offsetof(ReceivePacket, gimbal_controllable) == 103, "偏移变化");
static_assert(offsetof(ReceivePacket, reserved_telemetry) == 104, "偏移变化");
static_assert(offsetof(ReceivePacket, crc8) == 242, "偏移变化");

} // namespace mcu


// ============================================================================
// IMU 通信协议（与大 yaw 转子固连的 IMU）
// IMU 安装位置: 固定在大 yaw 转子上，其欧拉角与陀螺给出该平台的姿态与角速度。
// ============================================================================
namespace imu {

constexpr size_t PREAMBLE_SIZE = 3;

#pragma pack(push, 1)
struct SendPacket
{
    uint8_t frame_header1 = 0xA7;
    uint8_t frame_header2 = 0xB6;
    uint8_t frame_header3 = 0xC5;
    uint8_t data_size = 0;              // 无数据载荷，仅心跳
    uint32_t crc32;
};

struct ReceivePacket
{
    uint8_t frame_header1 = 0xA7;
    uint8_t frame_header2 = 0xB6;
    uint8_t frame_header3 = 0xC5;
    uint8_t data_size = 52;
    float gx;                           // IMU 本体系角速度 (rad/s)
    float gy;
    float gz;
    float ax;                           // 加速度 (m/s²)
    float ay;
    float az;
    double euler_yaw;                   // 世界系欧拉角 (rad)，ZXY 约定
    double euler_pitch;
    double euler_roll;
    uint32_t dt_one_tenth_ms;           // 本帧间隔（0.1ms 单位）
    uint32_t crc32;
};
#pragma pack(pop)

// IMU 包长度与关键字段偏移（电控侧应逐字段核对）
static_assert(sizeof(imu::SendPacket) == 8, "IMU 心跳发送包长度应为 8");
static_assert(sizeof(imu::ReceivePacket) == 60, "IMU 接收包长度应为 60");
static_assert(offsetof(imu::ReceivePacket, euler_yaw) == 28, "IMU 偏移变化");
static_assert(offsetof(imu::ReceivePacket, dt_one_tenth_ms) == 52, "IMU 偏移变化");
static_assert(offsetof(imu::ReceivePacket, crc32) == 56, "IMU 偏移变化");

} // namespace imu

}  // namespace com
}  // namespace bcl
