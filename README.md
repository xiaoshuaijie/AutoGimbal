# AutoGimbal

## 1. 模块作用 / Purpose

控制线程每 1 ms 更新俯仰和偏航。各轴独立选择串级 PID 或模型控制与扩张状态观测器（MBC + ESO）。控制器在构造时确定。切换工作模式或进入放松状态不会改变选型。模块不生成辨识激励，也不记录样本。

The 1 ms control thread runs either cascaded PID or model-based control with an extended state observer on each axis. Controller selection is fixed at construction across all operating modes, including RELAX. The module generates no identification signals and records no samples.

`AutoGimbal::Solve()` 每拍调用一次 `AutoGimbalKinematics::ComputeEulerRates()`，用横滚角、俯仰角和机体系 Y、Z 轴角速度求出 ZYX 俯仰和偏航欧拉角速度（rad/s）。偏航分母 `cos(pitch)` 的下限为 0.2。PID、`AutoGimbalMbc::Reset(pit_rate, yaw_rate)` 和 `Step()` 共用这组反馈。

Once per tick, `AutoGimbal::Solve()` converts the body Y and Z rates to ZYX pitch and yaw rates (rad/s) using roll and pitch. The yaw denominator `cos(pitch)` has a lower bound of 0.2. Both PID loops and the MBC observer reset and control step use these Euler rates.

在非手动模式且 `CMD::GetAIGimbalStatus()` 为真时，命令为绝对姿态轨迹，包含角度、角速度、角加速度（rad、rad/s、rad/s²）。手动模式对操作量积分，低灵敏度模式使用 0.1 倍输入。两者切换时保留目标和 PID 状态。

In non-manual mode with valid AI gimbal status, the command specifies absolute angles, rates and accelerations (rad, rad/s, rad/s²). Manual inputs integrate into angle targets. Switching between normal and low sensitivity preserves targets and PID state and changes manual input scaling from 1 to 0.1 or back.

## 2. 构造接口 / Constructor

```cpp
AutoGimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, const Param& param = /* defaults in AutoGimbal.hpp */ {});
```

- `cmd` 提供控制模式及上下线事件。两个电机实例按俯仰、偏航顺序传入。 / Supply the command source and the two motors in pitch, yaw order.
- `param` 配置线程、话题、四个 PID 环、零点、俯仰限位、方向、前馈及模型。 / Configure scheduling, topics, four PID loops, zeros, pitch limits, direction, feedforward and the model.
- `param.mbc.enable_pit` 和 `enable_yaw` 各自为 `false` 时使用 PID，设为 `true` 才请求 MBC。任一所需模型校验失败时，记录错误并使用双轴 PID。 / Each flag selects PID when false and requests MBC when true. An invalid requested model logs an error and falls back to PID on both axes.
- 俯仰模型要求 `mbc.j_pit > 0`。偏航或涉及偏航惯量的交叉补偿要求 `j_yaw0 > hypot(j_yaw_c2, j_yaw_s2)`。启用前检查 `AutoGimbalMbc::Valid` 的全部条件。 / Use measured model values. Pitch requires positive inertia. Yaw and cross-compensation terms involving yaw inertia require the stated lower bound. Check all constraints in `AutoGimbalMbc::Valid`.
- `AutoGimbalEvent` 提供 `SET_MODE_RELAX`、`SET_MODE_COMMON`、`SET_MODE_LOW_SENSITIVITY` 和 `SET_MODE_AUTOPATROL`。等待 IMU 时保持停控，运行时反馈超时、冻结或输出异常会锁存故障。先放松再重新使能。 / Bind the four mode events via `GetEvent()`. Control waits for the IMU at startup. A runtime timeout, frozen gyro or invalid output latches a fault. Request RELAX before re-enabling.

## 3. Topic

| 默认名 / Default | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `gimbal_cmd` | 订阅 / In | `CMD::GimbalCMD` | 目标 / Command |
| `ahrs_euler` | 订阅 / In | `LibXR::EulerAngle<float>` | 姿态 / Attitude |
| `bmi088_gyro` | 订阅 / In | `Eigen::Matrix<float, 3, 1>` | 机体系角速度 / Body rates |
| `yawmotor_angle` | 发布 / Out | `float` | 偏航电机相对角 / Relative yaw motor angle |
| `pitchmotor_angle` | 发布 / Out | `float` | 俯仰电机相对角 / Relative pitch motor angle |

## 4. 配置示例 / Configuration example

先创建命令、电机和 IMU 实例。以下示例以双 PID 和零增益开始，使用前须按硬件配置增益、方向、限位和零点。修改后重新生成、编译并烧录。

Create the command, motor and IMU instances first. This example starts with PID and zero gains. Configure gains, directions, limits and offsets for the hardware. Regenerate, rebuild and flash after changing the configuration.

```yaml
modules:
  - module: xiaoshuaijie/AutoGimbal
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_yaw: motor_yaw
      - param:
          task_stack_depth: 3072
          pid_yaw_angle: '{}'
          pid_yaw_omega: '{}'
          pid_pit_angle: '{}'
          pid_pit_omega: '{}'
          pit_max_angle: 0.0f
          pit_min_angle: 0.0f
          pit_lc: 0.0f
          pit_theta: 0.0f
          yaw_k: 0.0f
          j_pit: 0.0f
          j_yaw: 0.0f
          pit_zero: 0.0f
          yaw_zero: 0.0f
          patrol_range: 0.0f
          patrol_omega: 0.0f
          reverse_flag: false
          thread_priority: LibXR::Thread::Priority::MEDIUM
          euler_topic_name: "ahrs_euler"
          gyro_topic_name: "bmi088_gyro"
          gimbal_cmd_topic_name: "gimbal_cmd"
          mbc:
            enable_pit: false
            enable_yaw: false
```

## 5. 依赖与硬件 / Dependencies and hardware

依赖 LibXR、`FHU-RoboMaster/CMD` 和 `FHU-RoboMaster/Motor`。每台设备只创建一个本模块实例。IMU 需发布带时间戳的姿态及角速度。核对电机状态编码、温度与力矩单位，当前驱动限幅采用 GM6020 的 ±2.223 N·m 和 75 °C 阈值。

Requires LibXR, `FHU-RoboMaster/CMD` and `FHU-RoboMaster/Motor`. Create one instance per device. Provide timestamped attitude and gyro data. Verify motor state codes, temperature and torque units. The driver model uses GM6020 limits of ±2.223 N·m and a 75 °C threshold.

主机测试 / Host tests (set `LIBXR` to the LibXR source directory)

```sh
g++ -std=c++20 -DLIBXR_DEFAULT_SCALAR=float -I"$LIBXR/src/core" -I"$LIBXR/src/utils" tests/control_test.cpp -o /tmp/auto_gimbal_test
/tmp/auto_gimbal_test
```

来源与许可 / Provenance and license — [NOTICE](NOTICE) · [Apache-2.0](LICENSE)
