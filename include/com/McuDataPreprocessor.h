#pragma once

#include "serial_comm/SerialCommProtocol.hpp"

#include <stdexcept>

namespace bcl {
namespace com {

// ============================================================================
// McuDataPreprocessor — MCU 收发数据预处理
// ============================================================================
class McuDataPreprocessor {
public:
    // ── 发送包预处理 ──
    mcu::SendPacket processSend(const mcu::SendPacket& packet);

    // ── 接收包预处理 ──
    mcu::ReceivePacket processReceive(const mcu::ReceivePacket& packet);

    // ── pitch 位置映射 ──
    // 接收（编码器原始角度 → 客户端 pitch 角度）:
    //     客户端角度 = pitch_position_scale * 编码器角度 + pitch_position_offset
    // 发送（客户端 pitch 目标 → 编码器目标）取接收映射的逆映射:
    //     编码器目标 = (客户端目标 - pitch_position_offset) / pitch_position_scale
    // 位置 PID 没有积分项与重力补偿，按发送方向直接标定会把稳态误差算进映射，
    // 因此只标定接收映射，发送方向由逆映射得到。
    // 默认值为当前标定值，由 bcl_pitch_calibration 测定后写回。
    float pitch_position_scale  = -0.99331875f;
    float pitch_position_offset = -0.08961275f;

    // pitch 位置的接收映射与逆映射（预处理使用）
    float pitchPositionFromRaw(float raw_angle) const {
        return pitch_position_scale * raw_angle + pitch_position_offset;
    }
    float pitchPositionToRaw(float client_angle) const {
        if (pitch_position_scale == 0.0f) {
            throw std::invalid_argument("McuDataPreprocessor: pitch_position_scale 不能为 0");
        }
        return (client_angle - pitch_position_offset) / pitch_position_scale;
    }

    float small_yaw_offset = -0.546097f;

    float max_big_yaw_torque = 6.561f;
    float max_roll_torque = 6.640f;
    float max_small_yaw_torque = 2.000f;
    float max_pitch_torque = 3.992f;

    float big_yaw_torque_receive_multiple = 8.0f;
    float roll_torque_receive_multiple = 8.0f;
    float small_yaw_torque_receive_multiple = 1.0f;
    float pitch_torque_receive_multiple = 4.0f;

    float big_yaw_dircetcion = -1.0f;
    // pitch_dircetcion 只作用于力矩方向；位置方向包含在 pitch_position_scale 里
    float pitch_dircetcion = -1.0f;
};

}  // namespace com
}  // namespace bcl
