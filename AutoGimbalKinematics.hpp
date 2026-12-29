// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/Gimbal (3efd9fc) for independent AutoGimbal control.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "pid.hpp"

/**
 * @brief 云台运动学与驱动限幅。 / AutoGimbal kinematics and driver limits.
 */
class AutoGimbalKinematics
{
 public:
  static constexpr float MIN_COS = 0.2f;
  static constexpr float LEGACY_GM6020_TORQUE_LIMIT = 0.741f * 3.0f;
  static constexpr float GM6020_OVER_TEMP_C = 75.0f;

  /// 停车和换向先清积分，抗饱和回滚只恢复清零后的值。
  /// Reset before taking the rollback snapshot so braking never restores stale I.
  static float CalculateYawRate(LibXR::PID<float>& pid, float target, float previous,
                                float feedback, float dt, float feedforward = 0.0f)
  {
    constexpr float STOP_BAND = 0.01f;
    const bool stopping = std::abs(target) <= STOP_BAND;
    if (stopping || target * previous < 0.0f)
    {
      pid.SetIntegralError(0.0f);
    }
    const float integral = pid.GetIntegralError();
    const float output = pid.Calculate(target, feedback, dt);
    if (stopping)
    {
      pid.SetIntegralError(0.0f);
    }
    return ApplyDriverAntiWindup(pid, integral, feedforward + output);
  }

  struct EulerRates
  {
    float pitch;
    float yaw;
  };

  /// 机体系角速度转 ZYX 欧拉角速度 (rad/s)，俯仰接近 ±90° 时限制偏航增益。
  /// Convert body rates to ZYX Euler rates (rad/s), bounding yaw gain near ±90° pitch.
  static EulerRates ComputeEulerRates(float roll_rad, float pitch_rad, float gyro_y,
                                      float gyro_z)
  {
    const float sr = std::sin(roll_rad);
    const float cr = std::cos(roll_rad);
    const float cp = std::max(std::cos(pitch_rad), MIN_COS);
    return {gyro_y * cr - gyro_z * sr, (gyro_y * sr + gyro_z * cr) / cp};
  }

  /**
   * @brief 按旧版 GM6020 驱动规则计算有效请求，保留欧拉角正方向。
   *        Apply legacy GM6020 limits in Euler coordinates, before motor reversal.
   */
  static float ComputeEffectiveTorque(float requested_torque, uint8_t motor_state,
                                      float motor_temp_c)
  {
    if (motor_state != 1 || !std::isfinite(requested_torque) ||
        !std::isfinite(motor_temp_c) || motor_temp_c > GM6020_OVER_TEMP_C)
    {
      return 0.0f;
    }
    return std::clamp(requested_torque, -LEGACY_GM6020_TORQUE_LIMIT,
                      LEGACY_GM6020_TORQUE_LIMIT);
  }

  /**
   * @brief 解析加速度过零时仍使用解析值，仅缺少解析值时差分。
   *        Use analytic acceleration through zero crossings. Differentiate only
   *        when the reference provides no acceleration.
   */
  static float ComputeInertiaFeedforward(float target_omega, float last_omega,
                                         float analytic_ddot, bool has_analytic_accel,
                                         float dt, float inertia,
                                         float max_accel = 200.0f)
  {
    if (!std::isfinite(dt) || dt <= 0.0f || !std::isfinite(inertia) || inertia <= 0.0f ||
        !std::isfinite(max_accel) || max_accel <= 0.0f || !std::isfinite(target_omega) ||
        !std::isfinite(last_omega) || !std::isfinite(analytic_ddot))
    {
      return 0.0f;
    }
    const float accel =
        has_analytic_accel ? analytic_ddot : (target_omega - last_omega) / dt;
    return inertia * std::clamp(accel, -max_accel, max_accel);
  }

  /**
   * @brief 仅回滚加剧驱动饱和的积分增量，总输出包含前馈。
   *        Undo only integral updates that deepen saturation after feedforward.
   */
  static float ApplyDriverAntiWindup(LibXR::PID<float>& pid, float prev_integral,
                                     float total_output,
                                     float driver_limit = LEGACY_GM6020_TORQUE_LIMIT)
  {
    if (std::abs(total_output) > driver_limit && pid.I() > 0.0f)
    {
      const float cur_integral = pid.GetIntegralError();
      if ((total_output > 0.0f && cur_integral > prev_integral) ||
          (total_output < 0.0f && cur_integral < prev_integral))
      {
        pid.SetIntegralError(prev_integral);
        total_output += (prev_integral - cur_integral) * pid.I();
      }
    }
    return total_output;
  }
};

/**
 * @brief 多个事件源向唯一控制线程发布模式，放松标志只由控制线程清除。
 *        Multiple publishers, one control thread. Only the consumer clears RELAX.
 *
 * LibXR::LatestSnapshot 仅支持单生产者。将模式与待处理标志合并为一次原子发布，
 * 避免中断抢占线程时丢失放松事件。模式编号使用低 30 位。
 * LibXR::LatestSnapshot is single-producer. Publish the mode (low 30 bits) and
 * sticky flags together so an interrupt can preempt another publisher safely.
 */
template <typename ModeEnum>
class AutoGimbalModeSync
{
  static_assert(std::is_enum_v<ModeEnum>);
  static_assert(std::atomic<uint32_t>::is_always_lock_free);

 public:
  /// 线程或中断请求模式。 / Request a mode from a thread or ISR.
  void RequestMode(ModeEnum mode, bool is_relax)
  {
    const uint32_t request =
        (static_cast<uint32_t>(mode) & MODE_MASK) | PENDING | (is_relax ? RELAX : 0U);
    uint32_t previous = state_.load(std::memory_order_relaxed);
    while (!state_.compare_exchange_weak(previous, request | (previous & RELAX),
                                         std::memory_order_release,
                                         std::memory_order_relaxed))
    {
    }
  }

  /**
   * @brief 每拍返回最新模式，返回值表示是否有新请求。初始模式为零。
   *        Always read the latest mode (initially zero). Return true on a new request.
   */
  bool ConsumeOnControlThread(ModeEnum& out_mode, bool& out_forced_relax)
  {
    const uint32_t state = state_.fetch_and(MODE_MASK, std::memory_order_acquire);
    out_mode = static_cast<ModeEnum>(state & MODE_MASK);
    out_forced_relax = (state & RELAX) != 0U;
    return (state & PENDING) != 0U;
  }

  /// 下发前检查本拍新到的放松事件。 / Check for a mid-tick RELAX before output.
  bool HasPendingRelax() const
  {
    return (state_.load(std::memory_order_acquire) & RELAX) != 0U;
  }

 private:
  static constexpr uint32_t RELAX = 1U << 31;
  static constexpr uint32_t PENDING = 1U << 30;
  static constexpr uint32_t MODE_MASK = ~(RELAX | PENDING);
  std::atomic<uint32_t> state_{0};
};
