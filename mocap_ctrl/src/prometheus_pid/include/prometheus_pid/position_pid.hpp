#ifndef PROMETHEUS_PID__POSITION_PID_HPP_
#define PROMETHEUS_PID__POSITION_PID_HPP_

#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace prometheus_pid
{

struct Gains
{
  Eigen::Vector3d kp{2.0, 2.0, 2.0};
  Eigen::Vector3d kv{2.0, 2.0, 2.0};
  Eigen::Vector3d ki{0.3, 0.3, 0.3};
  Eigen::Vector3d integral_max{0.5, 0.5, 0.5};
  double mass_kg{1.0};
  double hover_throttle{0.5};
  double tilt_max_rad{0.17453292519943295};
  bool adaptive_thrust{false};
  double thrust_delay_s{0.04};
  double thrust_sample_tolerance_s{0.015};
};

struct State
{
  // 位置和速度在 ENU 世界系中表达，单位分别为 m 和 m/s。attitude 将机体 FLU 向量旋转到 ENU。
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  Eigen::Quaterniond attitude;
  double yaw;
  bool offboard;
};

struct Reference
{
  // 三个向量依次为 ENU 下的位置、速度和加速度。yaw 是绕世界 +Z 的航向角，单位为 rad。
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  Eigen::Vector3d acceleration;
  double yaw;
};

struct AttitudeTarget
{
  double roll;
  double pitch;
  double yaw;
  double throttle;
};

class PositionPid
{
public:
  explicit PositionPid(Gains gains);
  void reset();
  AttitudeTarget update(const State & state, const Reference & reference, double dt_s);

  // 两种样本共用同一时钟。IMU 输入为机体 FLU 的 Z 轴比力（m/s²），水平静置时约为 +g。
  void record_applied_throttle(double stamp_s, double throttle);
  bool observe_acceleration(double stamp_s, double body_accel_z);
  void clear_thrust_samples();
  double thrust_to_acceleration() const;

private:
  struct ThrottleSample
  {
    double stamp_s;
    double throttle;
  };

  Gains gains_;
  Eigen::Vector3d integral_{Eigen::Vector3d::Zero()};
  double nominal_thrust_to_acceleration_;
  double thrust_to_acceleration_;
  double thrust_covariance_{1.0};
  std::deque<ThrottleSample> thrust_samples_;
  std::optional<double> latest_throttle_stamp_;
  std::optional<double> latest_acceleration_stamp_;
};

}  // namespace prometheus_pid

#endif  // PROMETHEUS_PID__POSITION_PID_HPP_
