// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/Gimbal (3efd9fc) for independent AutoGimbal control.
#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 双轴云台，分轴选择串级 PID 或模型控制与扩张状态观测器 / Two-axis gimbal with per-axis cascaded PID or model-based control with ESO
depends:
- id: FHU-RoboMaster/CMD
  ref: same-or-dev
- id: FHU-RoboMaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "AutoGimbalGuard.hpp"
#include "AutoGimbalKinematics.hpp"
#include "AutoGimbalMbc.hpp"
#include "CMD.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "logger.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/// 云台最大角速度输入 (rad/s)
/// Maximum angular-velocity input of the gimbal (rad/s)
static constexpr float AUTO_GIMBAL_YAW_MAX_SPEED = 5.0f;
static constexpr float AUTO_GIMBAL_PIT_MAX_SPEED =
    static_cast<float>(LibXR::TWO_PI) * 2.0f;

/**
 * @brief 云台模式事件。
 *        AutoGimbal mode events.
 */
enum class AutoGimbalEvent : uint8_t
{
  SET_MODE_RELAX,            ///< 放松：失能电机，目标清零
                             ///< Relax: motors disabled, targets cleared
  SET_MODE_COMMON,           ///< 常规控制
                             ///< Normal control
  SET_MODE_AUTOPATROL,       ///< 自动巡逻
                             ///< Automatic patrol
  SET_MODE_LOW_SENSITIVITY,  ///< 低灵敏度：操作员输入乘以 0.1
                             ///< Low sensitivity: operator input scaled by 0.1
};

/**
 * @brief 各轴在构造时选择控制器，工作模式仅改变目标的解析方式。
 *        Controller selection is fixed at construction. Operating modes affect targets.
 */
class AutoGimbal
{
 public:
  /**
   * @brief 云台配置参数。
   *        AutoGimbal configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_yaw_angle;  ///< yaw 角度环 PID
    ///< Yaw angle-loop PID
    LibXR::PID<float>::Param pid_yaw_omega;  ///< yaw 角速度环 PID
    ///< Yaw angular-velocity-loop PID
    LibXR::PID<float>::Param pid_pit_angle;  ///< pitch 角度环 PID
    ///< Pitch angle-loop PID
    LibXR::PID<float>::Param pid_pit_omega;  ///< pitch 角速度环 PID
    ///< Pitch angular-velocity-loop PID
    float pit_max_angle;  ///< pitch 电机角度上限 (rad)，上下限均为 0 时不限位
    ///< Pitch motor angle upper limit (rad); limiting is disabled when both limits are 0
    float pit_min_angle;  ///< pitch 电机角度下限 (rad)
    ///< Pitch motor angle lower limit (rad)
    float pit_lc;  ///< pitch 质心距离 (m，水平向上为正) 乘以质心重力 (N)
    ///< Pitch center-of-mass distance (m, positive upward from the horizontal) times its
    ///< weight (N)
    float pit_theta;  ///< pitch 质心与重力轴线夹角 (rad)
    ///< Angle between the pitch center of mass and the gravity axis (rad)
    float yaw_k;  ///< yaw 阻尼系数，乘以 yaw 电机角速度
    ///< Yaw damping coefficient, multiplies the yaw motor angular velocity
    float j_pit;  ///< pitch 转动惯量 (kg·m^2)
    ///< Pitch moment of inertia (kg·m^2)
    float j_yaw;  ///< yaw 转动惯量 (kg·m^2)
    ///< Yaw moment of inertia (kg·m^2)
    float pit_zero;  ///< pitch 电机零点 (rad)
    ///< Pitch motor zero point (rad)
    float yaw_zero;  ///< yaw 电机零点 (rad)
    ///< Yaw motor zero point (rad)
    float patrol_range;  ///< 自动巡逻的 pitch 摆动幅度
    ///< Pitch oscillation amplitude of the automatic patrol
    float patrol_omega;  ///< 自动巡逻的角频率，时间以 ms 计 (rad/ms)
    ///< Angular frequency of the automatic patrol, time in ms (rad/ms)
    bool reverse_flag;  ///< pitch 电机角与欧拉角同向为 true
    ///< True when the pitch motor angle and the Euler angle have the same direction
    LibXR::Thread::Priority thread_priority;  ///< 线程优先级
    ///< Thread priority
    const char* euler_topic_name;  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name;  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name;  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
    AutoGimbalMbc::Param mbc{};  ///< 分轴启用模型控制，未配置的轴沿用串级 PID
  };

  /**
   * @brief 构造 AutoGimbal，创建控制线程并注册模式事件。
   *        Construct AutoGimbal, create the control thread and register the mode events.
   *
   * @param cmd 命令模块实例。
   *            Command Module instance.
   * @param motor_pit pitch 轴电机。
   *                  Pitch axis motor.
   * @param motor_yaw yaw 轴电机。
   *                  Yaw axis motor.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  AutoGimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw,
             const Param& param = {.task_stack_depth = 2048,
                                   .pid_yaw_angle = {.k = 0.0f,
                                                     .p = 0.0f,
                                                     .i = 0.0f,
                                                     .d = 0.0f,
                                                     .i_limit = 0.0f,
                                                     .out_limit = 0.0f,
                                                     .cycle = true},
                                   .pid_yaw_omega = {.k = 0.0f,
                                                     .p = 0.0f,
                                                     .i = 0.0f,
                                                     .d = 0.0f,
                                                     .i_limit = 0.0f,
                                                     .out_limit = 0.0f,
                                                     .cycle = true},
                                   .pid_pit_angle = {.k = 0.0f,
                                                     .p = 0.0f,
                                                     .i = 0.0f,
                                                     .d = 0.0f,
                                                     .i_limit = 0.0f,
                                                     .out_limit = 0.0f,
                                                     .cycle = false},
                                   .pid_pit_omega = {.k = 0.0f,
                                                     .p = 0.0f,
                                                     .i = 0.0f,
                                                     .d = 0.0f,
                                                     .i_limit = 0.0f,
                                                     .out_limit = 0.0f,
                                                     .cycle = false},
                                   .pit_max_angle = 0.0f,
                                   .pit_min_angle = 0.0f,
                                   .pit_lc = 0.0f,
                                   .pit_theta = 0.0f,
                                   .yaw_k = 0.0f,
                                   .j_pit = 0.0f,
                                   .j_yaw = 0.0f,
                                   .pit_zero = 0.0f,
                                   .yaw_zero = 0.0f,
                                   .patrol_range = 0.0f,
                                   .patrol_omega = 0.0f,
                                   .reverse_flag = false,
                                   .thread_priority = LibXR::Thread::Priority::MEDIUM,
                                   .euler_topic_name = "ahrs_euler",
                                   .gyro_topic_name = "bmi088_gyro",
                                   .gimbal_cmd_topic_name = "gimbal_cmd",
                                   .mbc = {}})
      : cmd_(cmd),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        mbc_(ConfigureMbc(param.mbc)),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        yaw_k_(param.yaw_k),
        j_pit_(param.j_pit),
        j_yaw_(param.j_yaw),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        patrol_range_(param.patrol_range),
        patrol_omega_(param.patrol_omega),
        reverse_flag_(param.reverse_flag ? 1.0f : -1.0f),
        euler_topic_name_(param.euler_topic_name),
        gyro_topic_name_(param.gyro_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name)
  {
#if GIMBAL_IDENT_SIMPLE
    InitIdentSimple();
#endif
    thread_.Create(this, ThreadFunc, "AutoGimbalThread", param.task_stack_depth,
                   param.thread_priority);
    auto relax_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, AutoGimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->RequestMode(AutoGimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, AutoGimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          gimbal->RequestMode(static_cast<AutoGimbalEvent>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, relax_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, relax_callback);
    gimbal_event_.Register(static_cast<uint32_t>(AutoGimbalEvent::SET_MODE_RELAX),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(AutoGimbalEvent::SET_MODE_COMMON),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(AutoGimbalEvent::SET_MODE_AUTOPATROL),
                           callback);
    gimbal_event_.Register(
        static_cast<uint32_t>(AutoGimbalEvent::SET_MODE_LOW_SENSITIVITY), callback);
  }

  /**
   * @brief 获取云台模式事件对象，激活 AutoGimbalEvent 对应的事件 ID 即切换模式。
   *        Get the gimbal mode event object; activating the event ID of an
   * AutoGimbalEvent value switches the mode.
   *
   * @return 云台模式事件对象的引用。
   *         Reference to the gimbal mode event object.
   */
  LibXR::Event& GetEvent() { return gimbal_event_; }

 private:
  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 1 ms 执行一轮 Update、ParseCMD 与
   * Control。 Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 1 ms.
   *
   * @param gimbal AutoGimbal 实例指针。
   *               Pointer to the AutoGimbal instance.
   */
  static void ThreadFunc(AutoGimbal* gimbal)
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(
        gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->gyro_topic_name_);
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();
    auto last_wakeup = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      if (cmd_suber.Available())
      {
        gimbal->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        const auto stamp = euler_suber.GetTimestamp();
        gimbal->euler_timestamp_us_ = stamp;
        gimbal->euler_ = euler_suber.GetData();
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        // Use the timestamp paired with this sample, not the control thread wakeup.
        const auto stamp = gyro_suber.GetTimestamp();
        gimbal->gyro_data_ = gyro_suber.GetData();
        gimbal->gyro_timestamp_us_ = stamp;
        gyro_suber.StartWaiting();
      }

      gimbal->Update();
#if GIMBAL_IDENT_SIMPLE
      gimbal->ApplyLiveParams();
#endif
      if (gimbal->PrepareControl())
      {
        gimbal->ParseCMD();
        gimbal->Control();
      }
      LibXR::Thread::SleepUntil(last_wakeup, 1);
    }
  }

  /**
   * @brief 刷新电机反馈与采样间隔，并发布 yaw、pitch 电机相对零点的角度。
   *        Refresh the motor feedback and the sample interval, and publish the yaw and
   *        pitch motor angles relative to their zero points.
   */
  void Update()
  {
    const auto yaw_status = motor_yaw_->Update();
    const auto pit_status = motor_pit_->Update();
    yaw_feedback_ok_ = yaw_status == LibXR::ErrorCode::OK;
    pit_feedback_ok_ = pit_status == LibXR::ErrorCode::OK;
    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();

    auto now = LibXR::Timebase::GetMicroseconds();
    const auto period = now - last_online_time_;
    period_us_ = period.ToMicrosecond();
    dt_ = period.ToSecondf();
    this->last_online_time_ = now;

    abs_angle_pit_ = motor_pit_feedback_.abs_angle - pit_zero_;
    abs_angle_yaw_ = motor_yaw_feedback_.abs_angle - yaw_zero_;

    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit_);
  }

  /**
   * @brief 按 CMD 控制模式与云台模式解析命令，更新 yaw、pitch 目标及其导数。
   *        Parse the command according to the CMD control mode and the gimbal mode, and
   *        update the yaw and pitch targets and their derivatives.
   */
  void ParseCMD()
  {
#if GIMBAL_IDENT_SIMPLE
    if (StepIdentSimple())
    {
      return;
    }
#endif
    const bool manual = cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL;
    has_analytic_accel_ = !manual && cmd_.GetAIGimbalStatus();
    if (has_analytic_accel_)
    {
      target_yaw_cmd_ = cmd_data_.yaw;
      target_pit_cmd_ = cmd_data_.pit;
      target_pit_dot_ = cmd_data_.pit_dot;
      target_pit_ddot_ = cmd_data_.pit_ddot;
      target_yaw_dot_ = cmd_data_.yaw_dot;
      target_yaw_ddot_ = cmd_data_.yaw_ddot;
      return;
    }

    ClearDerivatives();
    if (manual)
    {
      const float scale =
          current_mode_ == AutoGimbalEvent::SET_MODE_LOW_SENSITIVITY ? 0.1f : 1.0f;
      target_yaw_cmd_ += cmd_data_.yaw * dt_ * AUTO_GIMBAL_YAW_MAX_SPEED * scale;
      target_pit_cmd_ += cmd_data_.pit * dt_ * AUTO_GIMBAL_PIT_MAX_SPEED * scale;
    }
    else if (current_mode_ == AutoGimbalEvent::SET_MODE_AUTOPATROL)
    {
      target_pit_cmd_ -= patrol_range_ * (2 / M_PI) *
                         asin(sin(patrol_omega_ * (LibXR::Timebase::GetMilliseconds() -
                                                   patrol_start_time))) /
                         1000.0f;
      target_yaw_cmd_ += dt_;
    }
    else
    {
      target_yaw_cmd_ -= cmd_data_.yaw * dt_ * AUTO_GIMBAL_YAW_MAX_SPEED;
      target_pit_cmd_ += cmd_data_.pit * dt_ * AUTO_GIMBAL_PIT_MAX_SPEED;
    }
  }

  /// 模式请求只在控制线程消费。 / Consume mode requests on the control thread.
  bool PrepareControl()
  {
    AutoGimbalEvent requested;
    bool forced_relax;
    mode_sync_.ConsumeOnControlThread(requested, forced_relax);
    // 放松至少占一整拍，下一拍再按最新请求重新使能。
    // Spend a full tick in RELAX. The latest request is retained for the next tick.
    const bool entering_relax =
        forced_relax && current_mode_ != AutoGimbalEvent::SET_MODE_RELAX;
    const auto mode = forced_relax ? AutoGimbalEvent::SET_MODE_RELAX : requested;
    const bool ready = FeedbackReady(mode != AutoGimbalEvent::SET_MODE_RELAX);
    // Keep the pending request until the first IMU sample. A latched fault
    // still needs an explicit RELAX, including the motor disable transition.
    ApplyMode(feedback_guard_.GetImuState() == AutoGimbalGuard::ImuState::WAITING
                  ? AutoGimbalEvent::SET_MODE_RELAX
                  : mode);
    if (!ready)
    {
      StopControl(entering_relax);
      return false;
    }
    return true;
  }

  void Control()
  {
    float out_pit = 0.0f;
    float out_yaw = 0.0f;

    PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);
    if (!feedback_guard_.CheckOutput(out_pit, out_yaw))
    {
      StopControl();
      return;
    }

    const float eff_pit = AutoGimbalKinematics::ComputeEffectiveTorque(
        out_pit, motor_pit_feedback_.state, motor_pit_feedback_.temp);
    const float eff_yaw = AutoGimbalKinematics::ComputeEffectiveTorque(
        out_yaw, motor_yaw_feedback_.state, motor_yaw_feedback_.temp);
    const Motor::MotorCmd yaw_motor_cmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                        .torque = eff_yaw};
    const Motor::MotorCmd pit_motor_cmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                        .torque = eff_pit * reverse_flag_};

    auto motor_control =
        [](Motor* motor, const Motor::Feedback& fb, const Motor::MotorCmd& cmd)
    {
      if (fb.state == 0)
      {
        motor->Enable();
      }
      else if (fb.state != 1)
      {
        motor->ClearError();
      }
      else
      {
        motor->Control(cmd);
      }
    };

    // 计算期间也可能失联。 / A loss of control may arrive during Solve().
    if (mode_sync_.HasPendingRelax())
    {
      StopControl();
      return;
    }
    motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    if (mode_sync_.HasPendingRelax())
    {
      StopControl();
      return;
    }
    motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
    if (mbc_ready_)
    {
      mbc_.Applied(eff_pit, eff_yaw);
    }
#if GIMBAL_IDENT_SIMPLE
    RecordIdentTick(eff_pit, eff_yaw);
#endif
  }

  CMD& cmd_;
  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  AutoGimbalMbc mbc_;
  AutoGimbalGuard feedback_guard_;
  uint64_t period_us_ = 0;
  bool mbc_ready_ = false;
  bool yaw_feedback_ok_ = false, pit_feedback_ok_ = false;
  uint64_t euler_timestamp_us_ = 0;
  Motor* motor_yaw_;
  Motor* motor_pit_;

  Motor::Feedback motor_yaw_feedback_{};
  Motor::Feedback motor_pit_feedback_{};

  CMD::GimbalCMD cmd_data_{};
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  uint64_t gyro_timestamp_us_ = 0;
  LibXR::EulerAngle<float> euler_{};

  LibXR::Event gimbal_event_;
  AutoGimbalModeSync<AutoGimbalEvent> mode_sync_;
  bool has_analytic_accel_ = false;
  AutoGimbalEvent current_mode_ = AutoGimbalEvent::SET_MODE_RELAX;

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");

  float pit_max_angle_ = 0.0f;
  float pit_min_angle_ = 0.0f;
  float pit_lc_ = 0.0f;
  float pit_theta_ = 0.0f;
  float yaw_k_ = 0.0f;
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float j_pit_ = 0.0f;
  float j_yaw_ = 0.0f;
  LibXR::CycleValue<float> pit_zero_ = 0.0f;
  LibXR::CycleValue<float> yaw_zero_ = 0.0f;
  float patrol_range_ = 0.0f;
  float patrol_omega_ = 0.0f;
  float target_pit_cmd_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;
  float abs_angle_pit_ = 0.0f;
  float last_pit_omega_ = 0.0f;
  float last_yaw_omega_ = 0.0f;
#if GIMBAL_YAW_OMEGA_TEST
  // Watch 直接写入有符号目标角速度 (rad/s)，上电和测试结束时均为零。
  volatile float yaw_test_omega_ = 0.0f;
  LibXR::MillisecondTimestamp yaw_test_start_ = 0;
#endif
#if GIMBAL_IDENT_SIMPLE
  AutoGimbalKinematics::EulerRates last_rates_{};
#endif
  float reverse_flag_ = 1.0f;
  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;
  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  LibXR::Thread thread_;

  static AutoGimbalMbc::Param ConfigureMbc(AutoGimbalMbc::Param p)
  {
    if ((p.enable_pit || p.enable_yaw) && !AutoGimbalMbc::Valid(p))
    {
      XR_LOG_ERROR("AutoGimbal: invalid MBC parameters, using PID");
      p.enable_pit = p.enable_yaw = false;
    }
    return p;
  }

  bool FeedbackReady(bool active)
  {
    const auto age_us = [&](uint64_t stamp) -> uint64_t
    {
      if (stamp == 0) return UINT64_MAX;
      return (last_online_time_ - LibXR::MicrosecondTimestamp(stamp)).ToMicrosecond();
    };
    const bool imu_finite = std::isfinite(euler_.Roll()) &&
                            std::isfinite(euler_.Pitch()) &&
                            std::isfinite(euler_.Yaw()) && std::isfinite(gyro_data_.y());
    const bool valid = yaw_feedback_ok_ && pit_feedback_ok_ && std::isfinite(abs_angle_pit_) &&
                       std::isfinite(abs_angle_yaw_) &&
                       std::isfinite(motor_pit_feedback_.temp) &&
                       std::isfinite(motor_yaw_feedback_.temp);
    return feedback_guard_.Allow(active, age_us(gyro_timestamp_us_),
                                 age_us(euler_timestamp_us_), period_us_, valid,
                                 gyro_data_.z(), motor_yaw_feedback_.omega, imu_finite);
  }

  void StopControl(bool disable = false)
  {
    if (disable)
    {
      motor_yaw_->Disable();
      motor_pit_->Disable();
    }
    else
    {
      motor_yaw_->Relax();
      motor_pit_->Relax();
    }
    ResetControllers();
#if GIMBAL_IDENT_SIMPLE
    OnStopIdentSimple();
#endif
  }

  void ResetControllers()
  {
    mbc_ready_ = false;
#if GIMBAL_YAW_OMEGA_TEST
    yaw_test_omega_ = 0.0f;
#endif
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    last_pit_omega_ = 0.0f;
    last_yaw_omega_ = 0.0f;
  }

  /**
   * @brief 把 pitch 电机角度上下限换算为欧拉角范围，并限制 pitch 目标；上下限均为 0
   * 时不限位。 Convert the pitch motor angle limits to an Euler angle range and clamp the
   *        pitch target; limiting is disabled when both limits are 0.
   *
   * @param target_pit 目标 pitch 角度 (rad)，被限幅后写回。
   *                   Target pitch angle (rad), clamped in place.
   * @param now_eulr_angle 当前 pitch 欧拉角 (rad)。
   *                       Current pitch Euler angle (rad).
   * @param now_motor_angle 当前 pitch 电机角度 (rad)。
   *                        Current pitch motor angle (rad).
   * @param motor_max 电机角度上限 (rad)。
   *                  Motor angle upper limit (rad).
   * @param motor_min 电机角度下限 (rad)。
   *                  Motor angle lower limit (rad).
   * @param sign 方向符号，电机角与欧拉角同向为 1，反向为 -1。
   *             Direction sign, 1 when the motor angle and the Euler angle have the same
   *             direction, -1 otherwise.
   */
  void PitchLimit(float& target_pit, float now_eulr_angle, float now_motor_angle,
                  float motor_max, float motor_min, float sign)
  {
    if ((motor_max == 0.0f) && (motor_min == 0.0f))
    {
      return;
    }

    LibXR::CycleValue<float> cycle_motor_min(motor_min);
    LibXR::CycleValue<float> cycle_motor_max(motor_max);

    float diff_min = cycle_motor_min - now_motor_angle;
    float diff_max = cycle_motor_max - now_motor_angle;
    float pitch_bound_0 = now_eulr_angle + diff_min / sign;
    float pitch_bound_1 = now_eulr_angle + diff_max / sign;

    float upper_bound = std::max(pitch_bound_0, pitch_bound_1);
    float lower_bound = std::min(pitch_bound_0, pitch_bound_1);
    target_pit = std::clamp(target_pit, lower_bound, upper_bound);
  }

  /**
   * @brief 解算两轴的力矩输出：角度环、角速度环、转动惯量前馈与补偿项。
   *        Solve the torque outputs of both axes: angle loop, angular-velocity loop,
   *        moment-of-inertia feedforward and compensation terms.
   *
   * @param pit_output pitch 轴输出。
   *                   Pitch axis output.
   * @param yaw_output yaw 轴输出。
   *                   Yaw axis output.
   * @param target_pit_angle 目标 pitch 角度 (rad)。
   *                         Target pitch angle (rad).
   * @param target_yaw_angle 目标 yaw 角度 (rad)。
   *                         Target yaw angle (rad).
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   */
  void Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt_)
  {
    const auto rates = AutoGimbalKinematics::ComputeEulerRates(
        euler_.Roll(), euler_.Pitch(), gyro_data_.y(), gyro_data_.z());
#if GIMBAL_IDENT_SIMPLE
    last_rates_ = rates;
#endif
    const float gravity = -pit_lc_ * sinf(euler_.Pitch() + pit_theta_);
    const auto& mbc = mbc_.GetParam();
    const float pit_error = target_pit_angle - euler_.Pitch();
    const float yaw_error = target_yaw_angle - euler_.Yaw();  // CycleValue 最短角差
    if (!mbc.enable_pit)
    {
      const float target_pit_omega =
          pid_pit_angle_.Calculate(pit_error, 0.0f, dt_) + target_pit_dot_;
      const float ff_pit = AutoGimbalKinematics::ComputeInertiaFeedforward(
          target_pit_omega, last_pit_omega_, target_pit_ddot_, has_analytic_accel_, dt_,
          j_pit_);
      const float prev_integral = pid_pit_omega_.GetIntegralError();
      const float fb_pit = pid_pit_omega_.Calculate(target_pit_omega, rates.pitch, dt_);
      pit_output = AutoGimbalKinematics::ApplyDriverAntiWindup(
          pid_pit_omega_, prev_integral, ff_pit + fb_pit + gravity);
      last_pit_omega_ = target_pit_omega;
    }
    if (!mbc.enable_yaw)
    {
      yaw_output = SolveYawPid(yaw_error, rates.yaw, dt_);
    }
    if (!mbc.enable_pit && !mbc.enable_yaw)
    {
      return;
    }

    if (!mbc_ready_)
    {
      mbc_.Reset(rates.pitch, rates.yaw);
      mbc_ready_ = true;
    }
    const AutoGimbalMbc::Reference ref{.pit_dot = target_pit_dot_,
                                       .pit_ddot = target_pit_ddot_,
                                       .yaw_dot = target_yaw_dot_,
                                       .yaw_ddot = target_yaw_ddot_};
    // Step 仅更新启用的轴，保留另一轴的 PID 输出。重力只补偿一次。
    mbc_.Step(dt_, pit_error, yaw_error, euler_.Pitch(), rates.pitch, rates.yaw,
              reverse_flag_ * abs_angle_pit_, motor_yaw_feedback_.omega, ref, gravity,
              pit_output, yaw_output);
  }

  float SolveYawPid(float yaw_error, float yaw_rate, float dt_)
  {
#if GIMBAL_YAW_OMEGA_TEST
    // 单独测试速度环，忽略角度环和前馈。仅允许在线手动常规模式。
    (void)yaw_error;
    const float requested = yaw_test_omega_;
    if (!cmd_.Online() || cmd_.GetCtrlMode() != CMD::Mode::CMD_OP_CTRL ||
        current_mode_ != AutoGimbalEvent::SET_MODE_COMMON || !std::isfinite(requested))
    {
      yaw_test_omega_ = 0.0f;
      pid_yaw_omega_.Reset();
      last_yaw_omega_ = 0.0f;
      return 0.0f;
    }
    // 调试器断开后也能结束阶跃。仅改变有效目标才重新计时。
    constexpr uint32_t kStepDurationMs = 2000;
    float target_yaw_omega = std::clamp(requested, -1.0f, 1.0f);
    const auto now = LibXR::Timebase::GetMilliseconds();
    if (target_yaw_omega != last_yaw_omega_)
    {
      yaw_test_start_ = now;
    }
    else if (target_yaw_omega != 0.0f &&
             (now - yaw_test_start_).ToMillisecond() >= kStepDurationMs)
    {
      yaw_test_omega_ = 0.0f;
      target_yaw_omega = 0.0f;
    }
    const float ff_yaw = 0.0f;
#else
    const float target_yaw_omega =
        pid_yaw_angle_.Calculate(yaw_error, 0.0f, dt_) + target_yaw_dot_;
    const float ff_yaw = AutoGimbalKinematics::ComputeInertiaFeedforward(
                             target_yaw_omega, last_yaw_omega_, target_yaw_ddot_,
                             has_analytic_accel_, dt_, j_yaw_) +
                         motor_yaw_feedback_.omega * yaw_k_;
#endif
    const float output = AutoGimbalKinematics::CalculateYawRate(
        pid_yaw_omega_, target_yaw_omega, last_yaw_omega_, yaw_rate, dt_, ff_yaw);
    last_yaw_omega_ = target_yaw_omega;
    return output;
  }

  void ClearDerivatives()
  {
    target_yaw_dot_ = 0.0f;
    target_yaw_ddot_ = 0.0f;
    target_pit_dot_ = 0.0f;
    target_pit_ddot_ = 0.0f;
  }

  /// 事件回调只发布请求。 / Callbacks only publish requests.
  void RequestMode(AutoGimbalEvent event)
  {
    mode_sync_.RequestMode(event, event == AutoGimbalEvent::SET_MODE_RELAX);
  }

  /// 仅控制线程切换模式。 / Only the control thread applies transitions.
  void ApplyMode(AutoGimbalEvent gimbal_event)
  {
    if (gimbal_event == current_mode_)
    {
      return;
    }
#if GIMBAL_YAW_OMEGA_TEST
    // 切换模式时丢弃旧指令，避免重新使能后继续转动。
    yaw_test_omega_ = 0.0f;
#endif
    // SET_MODE_COMMON 与 SET_MODE_LOW_SENSITIVITY 之间切换时保持目标与 PID 状态
    if ((current_mode_ == AutoGimbalEvent::SET_MODE_COMMON &&
         gimbal_event == AutoGimbalEvent::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == AutoGimbalEvent::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == AutoGimbalEvent::SET_MODE_COMMON))
    {
      current_mode_ = gimbal_event;
      return;
    }
    current_mode_ = gimbal_event;
    ClearDerivatives();
    has_analytic_accel_ = false;
    if (current_mode_ == AutoGimbalEvent::SET_MODE_RELAX)
    {
      target_pit_cmd_ = 0.0f;
      target_yaw_cmd_ = 0.0f;
#if GIMBAL_IDENT_SIMPLE
      ResetIdent(true);
#endif
      // StopControl() resets the controllers on a normal relaxed tick.
      return;
    }
    ResetControllers();
    target_pit_cmd_ = euler_.Pitch();
    target_yaw_cmd_ = euler_.Yaw();
    if (current_mode_ == AutoGimbalEvent::SET_MODE_AUTOPATROL)
    {
      patrol_start_time = LibXR::Timebase::GetMilliseconds();
    }
  }
#if GIMBAL_IDENT_SIMPLE
  void InitIdentSimple();
  void OnStopIdentSimple();
  void ComputeSafePitchBounds(float& lo, float& hi) const;
  void ResetIdent(bool flush);
  bool StepIdentSimple();
  void ApplyLiveParams();
  void PublishIdentTelemetry(float eff_pit, float eff_yaw, bool ctrl_ready) const;
  void RecordIdentTick(float eff_pit, float eff_yaw);
#endif
};

#if GIMBAL_IDENT_SIMPLE
#include <cstddef>

#include "ident_generator.hpp"
#if defined(__has_include)
#if __has_include("stm32h7xx.h")
#include "stm32h7xx.h"
#endif
#endif

// 与 gimbal-mbc-ident-pack/fit_gimbal_mbc.py 的 8 列 CSV 完全一致（32 B/样本）
struct GimbalIdentSample
{
  uint32_t t_us;
  uint32_t active;
  float pit;
  float yaw;
  float gyro_pit;
  float gyro_yaw;
  float u_pit;
  float u_yaw;
};
static_assert(sizeof(GimbalIdentSample) == 32);

static constexpr uint32_t kGimbalIdentMaxSamples = 9000;  // 288 KB in AXI SRAM

// 极简 RAM 控制/状态/在线调参结构体（位于非 Cache 的 DTCMRAM，OpenOCD/Ozone 可直接读写）
struct GimbalIdentCtl
{
  // cmd: 0=无, 1=PITCH_SWEEP, 2=PITCH_SINE, 3=YAW_TRAP, 4=STOP/RESET, 5=HOLD_PIT
  volatile uint32_t cmd;
  volatile uint32_t decim;       // 采样分频（1=1kHz, 4=250Hz）
  volatile float speed;          // rad/s
  volatile float accel;          // rad/s^2
  volatile float freq_hz;        // Hz
  volatile float amp;            // rad
  volatile float pit_center;     // rad
  volatile float pit_margin;     // 距机械限位安全裕度 (rad)，默认 0.04
  volatile int32_t cycles;       // 往复/周期次数

  volatile uint32_t active;      // 1=激励运行中, 0=空闲
  volatile uint32_t count;       // 已记录样本数
  volatile uint32_t capacity;    // 缓冲区容量 (9000)
  volatile uint32_t mode;        // 当前 AutoGimbalEvent (0=RELAX, 1=COMMON)
  volatile uint32_t ready;       // 1=本拍允许控制输出
  volatile float pit_lo;         // 实测安全 Pitch 下限 (rad)
  volatile float pit_hi;         // 实测安全 Pitch 上限 (rad)
  volatile float cur_pit;        // 当前 euler_.Pitch()
  volatile float cur_yaw;        // 当前 euler_.Yaw()
  volatile float cur_wpit;       // 当前欧拉 Pitch 角速度 (rad/s)
  volatile float cur_wyaw;       // 当前欧拉 Yaw 角速度 (rad/s)
  volatile float cur_gyro_z;     // 原始 gyro_z (rad/s，开 base_tau 前核对同向)
  volatile float cur_yaw_momega; // motor_yaw.omega (rad/s，开 base_tau 前核对同向)
  volatile float cur_eff_pit;    // 下发给电机的欧拉系 Pitch 力矩 eff_pit (N·m)
  volatile float cur_eff_yaw;    // 下发给电机的欧拉系 Yaw 力矩 eff_yaw (N·m)

  // 修改下面参数后写 apply_params=1 生效（无需拨 RELAX）；成功清 0，非法置 2
  volatile uint32_t apply_params;
  float pit_lc;
  float pit_theta;
  AutoGimbalMbc::Param mbc;
};
static_assert(offsetof(GimbalIdentCtl, mbc) == 108);
static_assert(sizeof(GimbalIdentCtl) == 200);

__attribute__((used)) inline GimbalIdentCtl g_gimbal_ident{};
#if defined(__arm__) || defined(__thumb__)
__attribute__((section(".axi_ram.gimbal_ident"), used))
#else
__attribute__((used))
#endif
alignas(32) inline GimbalIdentSample g_gimbal_ident_buf[kGimbalIdentMaxSamples]{};

namespace detail_gimbal_ident
{
inline gimbal_ident::IdentState state{};
inline float yaw_unwrapped = 0.0f;
inline uint32_t tick = 0;
inline bool active = false;
inline bool was_active = false;

inline void CleanCache(uint32_t count)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (count > 0u)
  {
    const uint32_t n = std::min(count, kGimbalIdentMaxSamples);
    SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(g_gimbal_ident_buf),
                            static_cast<int32_t>(n * sizeof(GimbalIdentSample)));
    __DSB();
  }
#else
  (void)count;
#endif
}
}  // namespace detail_gimbal_ident

inline void AutoGimbal::InitIdentSimple()
{
  g_gimbal_ident.capacity = kGimbalIdentMaxSamples;
  g_gimbal_ident.decim = 1u;
  g_gimbal_ident.pit_margin = 0.04f;
  g_gimbal_ident.pit_lc = pit_lc_;
  g_gimbal_ident.pit_theta = pit_theta_;
  g_gimbal_ident.mbc = mbc_.GetParam();
}

inline void AutoGimbal::OnStopIdentSimple()
{
  g_gimbal_ident.cmd = 0u;
  ResetIdent(true);
  PublishIdentTelemetry(0.0f, 0.0f, false);
}

inline void AutoGimbal::ComputeSafePitchBounds(float& lo, float& hi) const
{
  if (pit_max_angle_ == 0.0f && pit_min_angle_ == 0.0f)
  {
    lo = -0.25f;
    hi = 0.05f;
    return;
  }
  const float diff_min =
      LibXR::CycleValue<float>(pit_min_angle_) - motor_pit_feedback_.abs_angle;
  const float diff_max =
      LibXR::CycleValue<float>(pit_max_angle_) - motor_pit_feedback_.abs_angle;
  const float b0 = euler_.Pitch() + diff_min / reverse_flag_;
  const float b1 = euler_.Pitch() + diff_max / reverse_flag_;
  const float raw_margin = g_gimbal_ident.pit_margin;
  const float margin = std::clamp(raw_margin, 0.02f, 0.15f);
  lo = std::min(b0, b1) + margin;
  hi = std::max(b0, b1) - margin;
  if (lo > hi)
  {
    const float mid = 0.5f * (b0 + b1);
    lo = mid;
    hi = mid;
  }
}

inline void AutoGimbal::ResetIdent(bool flush)
{
  if (detail_gimbal_ident::was_active && flush)
  {
    const uint32_t idx = g_gimbal_ident.count;
    if (idx < kGimbalIdentMaxSamples)
    {
      g_gimbal_ident_buf[idx] = {
          static_cast<uint32_t>(static_cast<uint64_t>(last_online_time_)),
          0u,
          euler_.Pitch(),
          euler_.Yaw(),
          last_rates_.pitch,
          last_rates_.yaw,
          0.0f,
          0.0f,
      };
      g_gimbal_ident.count = idx + 1u;
    }
    detail_gimbal_ident::CleanCache(g_gimbal_ident.count);
  }
  detail_gimbal_ident::state.Reset();
  detail_gimbal_ident::active = false;
  detail_gimbal_ident::was_active = false;
  g_gimbal_ident.active = 0u;
}

inline bool AutoGimbal::StepIdentSimple()
{
  const uint32_t req = g_gimbal_ident.cmd;
  if (req != 0u)
  {
    g_gimbal_ident.cmd = 0u;
    float lo = -0.25f, hi = 0.05f;
    ComputeSafePitchBounds(lo, hi);
    if (req == 1u || req == 2u || req == 3u)
    {
      g_gimbal_ident.count = 0u;
      g_gimbal_ident.active = 1u;
      detail_gimbal_ident::tick = 0u;
      detail_gimbal_ident::was_active = false;
      detail_gimbal_ident::state.pit_lo = lo;
      detail_gimbal_ident::state.pit_hi = hi;
      detail_gimbal_ident::yaw_unwrapped = static_cast<float>(target_yaw_cmd_);
      if (req == 1u)
      {
        target_pit_cmd_ = std::clamp(target_pit_cmd_, lo, hi);
        detail_gimbal_ident::state.StartPitchSweep(g_gimbal_ident.speed,
                                                   g_gimbal_ident.cycles, lo, hi);
      }
      else if (req == 2u)
      {
        detail_gimbal_ident::state.StartPitchSine(g_gimbal_ident.pit_center,
                                                  g_gimbal_ident.freq_hz,
                                                  g_gimbal_ident.amp,
                                                  g_gimbal_ident.cycles, lo, hi);
      }
      else
      {
        detail_gimbal_ident::state.StartYawTrap(
            g_gimbal_ident.pit_center, g_gimbal_ident.speed, g_gimbal_ident.accel,
            g_gimbal_ident.cycles, detail_gimbal_ident::yaw_unwrapped,
            g_gimbal_ident.amp);
      }
    }
    else if (req == 4u)
    {
      ResetIdent(true);
    }
    else if (req == 5u)
    {
      ResetIdent(true);
      const float hold_pit = g_gimbal_ident.pit_center;
      target_pit_cmd_ = std::clamp(hold_pit, lo, hi);
    }
  }

  detail_gimbal_ident::active = gimbal_ident::StepIdent(
      detail_gimbal_ident::state, dt_, target_pit_cmd_,
      detail_gimbal_ident::yaw_unwrapped);
  if (detail_gimbal_ident::active)
  {
    g_gimbal_ident.active = 1u;
    ClearDerivatives();
    has_analytic_accel_ = false;
    target_yaw_cmd_ = detail_gimbal_ident::yaw_unwrapped;
    return true;
  }
  return false;
}

inline void AutoGimbal::ApplyLiveParams()
{
  if (g_gimbal_ident.apply_params != 1u)
  {
    return;
  }
  const AutoGimbalMbc::Param next = g_gimbal_ident.mbc;
  if ((next.enable_pit || next.enable_yaw) && !AutoGimbalMbc::Valid(next))
  {
    g_gimbal_ident.apply_params = 2u;
    return;
  }
  const auto prev = mbc_.GetParam();
  if (std::isfinite(g_gimbal_ident.pit_lc)) pit_lc_ = g_gimbal_ident.pit_lc;
  if (std::isfinite(g_gimbal_ident.pit_theta)) pit_theta_ = g_gimbal_ident.pit_theta;
  mbc_.SetParam(next);
  if ((next.enable_pit && !prev.enable_pit) || (next.enable_yaw && !prev.enable_yaw))
  {
    const auto rates = AutoGimbalKinematics::ComputeEulerRates(
        euler_.Roll(), euler_.Pitch(), gyro_data_.y(), gyro_data_.z());
    mbc_.Reset(rates.pitch, rates.yaw);
    mbc_ready_ = true;
  }
  if (!next.enable_pit && prev.enable_pit)
  {
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    last_pit_omega_ = 0.0f;
  }
  if (!next.enable_yaw && prev.enable_yaw)
  {
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    last_yaw_omega_ = 0.0f;
  }
  if (!next.enable_pit && !next.enable_yaw)
  {
    mbc_ready_ = false;
  }
  g_gimbal_ident.apply_params = 0u;
}

inline void AutoGimbal::PublishIdentTelemetry(float eff_pit, float eff_yaw,
                                              bool ctrl_ready) const
{
  float lo = -0.25f, hi = 0.05f;
  ComputeSafePitchBounds(lo, hi);
  const auto rates = AutoGimbalKinematics::ComputeEulerRates(
      euler_.Roll(), euler_.Pitch(), gyro_data_.y(), gyro_data_.z());
  g_gimbal_ident.mode = static_cast<uint32_t>(current_mode_);
  g_gimbal_ident.ready = ctrl_ready ? 1u : 0u;
  g_gimbal_ident.pit_lo = lo;
  g_gimbal_ident.pit_hi = hi;
  g_gimbal_ident.cur_pit = euler_.Pitch();
  g_gimbal_ident.cur_yaw = euler_.Yaw();
  g_gimbal_ident.cur_wpit = rates.pitch;
  g_gimbal_ident.cur_wyaw = rates.yaw;
  g_gimbal_ident.cur_gyro_z = gyro_data_.z();
  g_gimbal_ident.cur_yaw_momega = motor_yaw_feedback_.omega;
  g_gimbal_ident.cur_eff_pit = eff_pit;
  g_gimbal_ident.cur_eff_yaw = eff_yaw;
}

inline void AutoGimbal::RecordIdentTick(float eff_pit, float eff_yaw)
{
  PublishIdentTelemetry(eff_pit, eff_yaw, true);
  const uint32_t raw_decim = g_gimbal_ident.decim;
  const uint32_t decim = std::max<uint32_t>(1u, raw_decim);
  if (detail_gimbal_ident::active)
  {
    const uint32_t idx = g_gimbal_ident.count;
    if ((detail_gimbal_ident::tick++ % decim) == 0u && idx < kGimbalIdentMaxSamples)
    {
      g_gimbal_ident_buf[idx] = {
          static_cast<uint32_t>(static_cast<uint64_t>(last_online_time_)),
          1u,
          euler_.Pitch(),
          euler_.Yaw(),
          last_rates_.pitch,
          last_rates_.yaw,
          eff_pit,
          eff_yaw,
      };
      g_gimbal_ident.count = idx + 1u;
    }
    detail_gimbal_ident::was_active = true;
  }
  else if (detail_gimbal_ident::was_active)
  {
    const uint32_t idx = g_gimbal_ident.count;
    if (idx < kGimbalIdentMaxSamples)
    {
      g_gimbal_ident_buf[idx] = {
          static_cast<uint32_t>(static_cast<uint64_t>(last_online_time_)),
          0u,
          euler_.Pitch(),
          euler_.Yaw(),
          last_rates_.pitch,
          last_rates_.yaw,
          eff_pit,
          eff_yaw,
      };
      g_gimbal_ident.count = idx + 1u;
    }
    detail_gimbal_ident::CleanCache(g_gimbal_ident.count);
    detail_gimbal_ident::was_active = false;
    g_gimbal_ident.active = 0u;
  }
  else
  {
    g_gimbal_ident.active = 0u;
  }
}
#endif
