// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/Gimbal (3efd9fc) for independent AutoGimbal control.
#pragma once

#include <cmath>
#include <cstdint>

// Owned by the 1 kHz control thread. A fault during active control must not
// restart the previous command when the sensor begins publishing again.
class AutoGimbalGuard
{
 public:
  // IMU availability is independent of the latched control fault. WAITING
  // is only possible before the first fresh, finite gyro and Euler samples.
  enum class ImuState : uint8_t
  {
    WAITING,
    READY,
    UNAVAILABLE
  };

  enum class Fault : uint8_t
  {
    NONE,
    IMU_TIMEOUT,
    INVALID_FEEDBACK,
    FROZEN_GYRO,
    INVALID_OUTPUT
  };

  static constexpr uint32_t TIMEOUT_US = 50000;

  bool Allow(bool active, uint64_t gyro_age_us, uint64_t euler_age_us, uint64_t period_us,
             bool feedback_ok, float gyro_z, float motor_omega, bool imu_finite = true)
  {
    const bool fresh = gyro_age_us <= TIMEOUT_US && euler_age_us <= TIMEOUT_US;
    const bool valid_imu = imu_finite && std::isfinite(gyro_z);
    // Observe the IMU even in RELAX. Releasing a fault must never restore
    // the power-on exception for missing samples.
    if (fresh && valid_imu)
      imu_state_ = ImuState::READY;
    else if (imu_state_ != ImuState::WAITING)
      imu_state_ = ImuState::UNAVAILABLE;

    if (!active)
    {
      fault_ = Fault::NONE;
      unchanged_us_ = 0;
      return false;
    }
    if (fault_ != Fault::NONE) return false;

    if (!fresh)
    {
      if (imu_state_ == ImuState::WAITING) return false;
      fault_ = Fault::IMU_TIMEOUT;
    }
    else if (!feedback_ok || period_us == 0 || period_us > TIMEOUT_US || !valid_imu ||
             !std::isfinite(motor_omega))
    {
      fault_ = Fault::INVALID_FEEDBACK;
    }
    else
    {
      // The encoder measures relative motion, the IMU measures body motion.
      // Only diagnose an exactly frozen sample, not a difference in speeds.
      if (std::abs(motor_omega) >= 0.5f && gyro_z == last_gyro_z_)
      {
        unchanged_us_ += static_cast<uint32_t>(period_us);
        if (unchanged_us_ >= TIMEOUT_US) fault_ = Fault::FROZEN_GYRO;
      }
      else
      {
        unchanged_us_ = 0;
      }
      last_gyro_z_ = gyro_z;
    }
    return fault_ == Fault::NONE;
  }

  bool CheckOutput(float pit, float yaw)
  {
    if (!std::isfinite(pit) || !std::isfinite(yaw)) fault_ = Fault::INVALID_OUTPUT;
    return fault_ == Fault::NONE;
  }

  Fault GetFault() const { return fault_; }
  ImuState GetImuState() const { return imu_state_; }

 private:
  Fault fault_ = Fault::NONE;
  ImuState imu_state_ = ImuState::WAITING;
  uint32_t unchanged_us_ = 0;
  float last_gyro_z_ = 0.0f;
};
