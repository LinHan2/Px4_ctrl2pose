// SPDX-License-Identifier: Apache-2.0

#include "prometheus_pid/position_pid.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <prometheus_msgs/msg/attitude_target.hpp>
#include <prometheus_msgs/msg/uav_command.hpp>
#include <prometheus_msgs/msg/uav_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>

namespace prometheus_pid
{
namespace
{

using Clock = std::chrono::steady_clock;
using prometheus_msgs::msg::AttitudeTarget;
using prometheus_msgs::msg::UAVCommand;
using prometheus_msgs::msg::UAVState;

template<typename T>
Eigen::Vector3d vector_from(const std::array<T, 3> & array)
{
  return {array[0], array[1], array[2]};
}

Eigen::Quaterniond orientation_from(const Eigen::Vector3d & rpy)
{
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
}

class PositionController final : public rclcpp::Node
{
public:
  PositionController()
  : Node("position_controller"), pid_(read_gains()),
    state_timeout_s_(declare_parameter("state_timeout_s", 0.5)),
    takeoff_height_(declare_parameter("takeoff_height", 1.0))
  {
    const double update_hz = declare_parameter("update_hz", 50.0);
    if (!std::isfinite(update_hz) || update_hz <= 0.0 ||
      !std::isfinite(state_timeout_s_) || state_timeout_s_ <= 0.0 ||
      !std::isfinite(takeoff_height_) || takeoff_height_ <= 0.0)
    {
      throw std::invalid_argument("update_hz, state_timeout_s and takeoff_height must be positive");
    }

    state_sub_ = create_subscription<UAVState>(
      "prometheus/state", rclcpp::SensorDataQoS(),
      [this](UAVState::ConstSharedPtr message) {on_state(*message);});
    command_sub_ = create_subscription<UAVCommand>(
      "prometheus/command", 10,
      [this](UAVCommand::ConstSharedPtr message) {on_command(*message);});
    attitude_pub_ = create_publisher<prometheus_msgs::msg::AttitudeTarget>(
      "prometheus/attitude_target", 10);
    if (get_parameter("adaptive_thrust").as_bool()) {
      const auto qos = rclcpp::SensorDataQoS();
      thrust_gain_pub_ = create_publisher<std_msgs::msg::Float64>(
        "prometheus/thrust_to_acceleration", qos);
      landed_sub_ = create_subscription<std_msgs::msg::Bool>(
        "prometheus/landed", qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          airborne_ = !msg->data;
          landed_received_ = Clock::now();
          if (!airborne_) {
            pid_.clear_thrust_samples();
          }
        });
      applied_sub_ = create_subscription<AttitudeTarget>(
        "prometheus/attitude_applied", qos,
        [this](AttitudeTarget::ConstSharedPtr msg) {
          if (can_estimate_thrust() && stamp_is_fresh(msg->header.stamp)) {
            pid_.record_applied_throttle(rclcpp::Time(msg->header.stamp).seconds(), msg->throttle);
          }
        });
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "prometheus/imu", qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
          if (can_estimate_thrust() && stamp_is_fresh(msg->header.stamp) &&
            msg->linear_acceleration_covariance[0] != -1.0 &&
            pid_.observe_acceleration(rclcpp::Time(msg->header.stamp).seconds(),
              msg->linear_acceleration.z))
          {
            std_msgs::msg::Float64 gain;
            gain.data = pid_.thrust_to_acceleration();
            thrust_gain_pub_->publish(gain);
          }
        });
    }
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("prometheus/target", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / update_hz), [this]() {update();});
  }

private:
  Eigen::Vector3d gains_from(const char * xy_name, const char * z_name, double default_value)
  {
    const double xy = declare_parameter(xy_name, default_value);
    const double z = declare_parameter(z_name, default_value);
    if (!std::isfinite(xy) || xy < 0.0 || !std::isfinite(z) || z < 0.0) {
      throw std::invalid_argument("PID gains and integral limits must be finite and nonnegative");
    }
    return {xy, xy, z};
  }

  Gains read_gains()
  {
    Gains gains;
    gains.kp = gains_from("kp_xy", "kp_z", 2.0);
    gains.kv = gains_from("kv_xy", "kv_z", 2.0);
    gains.ki = gains_from("ki_xy", "ki_z", 0.3);
    gains.integral_max = gains_from("integral_max_xy", "integral_max_z", 0.5);
    gains.mass_kg = declare_parameter("quad_mass", 1.0);
    gains.hover_throttle = declare_parameter("hover_throttle", 0.5);
    gains.adaptive_thrust = declare_parameter("adaptive_thrust", false);
    gains.thrust_delay_s = declare_parameter("thrust_delay_s", 0.04);
    gains.thrust_sample_tolerance_s = declare_parameter("thrust_sample_tolerance_s", 0.015);
    if (!std::isfinite(gains.thrust_delay_s) || gains.thrust_delay_s < 0.0 ||
      !std::isfinite(gains.thrust_sample_tolerance_s) || gains.thrust_sample_tolerance_s <= 0.0)
    {
      throw std::invalid_argument("Thrust delay must be nonnegative and tolerance positive");
    }
    const double tilt_max_deg = declare_parameter("tilt_angle_max_deg", 10.0);
    if (!std::isfinite(gains.mass_kg) || gains.mass_kg <= 0.0 ||
      !std::isfinite(gains.hover_throttle) || gains.hover_throttle <= 0.0 ||
      gains.hover_throttle > 1.0 || !std::isfinite(tilt_max_deg) ||
      tilt_max_deg <= 0.0 || tilt_max_deg >= 90.0)
    {
      throw std::invalid_argument("Invalid mass, hover throttle or tilt limit");
    }
    constexpr double degrees_to_radians = 0.017453292519943295;
    gains.tilt_max_rad = tilt_max_deg * degrees_to_radians;
    return gains;
  }

  void clear_target()
  {
    // 一并清除目标、位置积分和待配对样本。状态恢复后需收到新任务，才会重新发布姿态。
    reference_.reset();
    pid_.reset();
    pid_.clear_thrust_samples();
  }

  void on_state(const UAVState & message)
  {
    const Eigen::Vector3d position = vector_from(message.position);
    const Eigen::Vector3d velocity = vector_from(message.velocity);
    const Eigen::Vector3d attitude = vector_from(message.attitude);
    if (!message.connected || !message.odom_valid ||
      !position.allFinite() || !velocity.allFinite() || !attitude.allFinite())
    {
      if (reference_) {
        RCLCPP_WARN(get_logger(), "Invalid flight state. Cleared position target");
        clear_target();
      }
      state_.reset();
      return;
    }
    state_ = State{
      position, velocity, orientation_from(attitude), attitude.z(), message.mode == "OFFBOARD"
    };
    state_received_ = Clock::now();
    armed_ = message.armed;
    if (imu_sub_ && !can_estimate_thrust()) {
      pid_.clear_thrust_samples();
    }
  }

  bool state_is_fresh(Clock::time_point now) const
  {
    return state_ && std::chrono::duration<double>(now - state_received_).count() <= state_timeout_s_;
  }

  bool can_estimate_thrust() const
  {
    // 只在接近水平的离地飞行中辨识推力。机体 +Z 在世界 +Z 上的投影等于倾角余弦。
    constexpr double min_vertical_alignment = 0.9659258262890683;  // cos(15 degrees)
    const auto now_steady = Clock::now();
    return reference_ && armed_ && airborne_ && state_is_fresh(now_steady) && state_->offboard &&
           std::chrono::duration<double>(now_steady - landed_received_).count() <= state_timeout_s_ &&
           (state_->attitude * Eigen::Vector3d::UnitZ()).z() >= min_vertical_alignment;
  }

  bool stamp_is_fresh(const builtin_interfaces::msg::Time & stamp) const
  {
    // 油门与 IMU 的采样年龄使用 ROS 时间。飞行状态的接收超时和 PID 步长使用单调时钟。
    if (stamp.sec < 0 || (stamp.sec == 0 && stamp.nanosec == 0)) {
      return false;
    }
    const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
    return age >= 0.0 && age <= state_timeout_s_;
  }

  void on_command(const UAVCommand & command)
  {
    if (command.agent_cmd == UAVCommand::LAND) {
      clear_target();
      return;
    }
    const auto now = Clock::now();
    if (!state_is_fresh(now)) {
      RCLCPP_WARN(get_logger(), "Position command requires a fresh valid flight state");
      return;
    }
    if (command.command_id != 0 && command.command_id <= last_command_id_) {
      RCLCPP_WARN(get_logger(), "Ignoring repeated or out-of-order command_id");
      return;
    }

    // 悬停以收到任务时的位置和航向为基准。MOVE 替换目标，TRAJECTORY 还提供速度和加速度前馈。
    Reference target{
      state_->position, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), state_->yaw
    };
    switch (command.agent_cmd) {
      case UAVCommand::INIT_POS_HOVER:
        target.position.z() += takeoff_height_;
        break;
      case UAVCommand::CURRENT_POS_HOVER:
        break;
      case UAVCommand::MOVE:
        if (command.move_mode != UAVCommand::XYZ_POS && command.move_mode != UAVCommand::TRAJECTORY) {
          RCLCPP_WARN(get_logger(), "The Prometheus PID accepts XYZ_POS and TRAJECTORY movement");
          return;
        }
        target.position = vector_from(command.position_ref);
        target.yaw = command.yaw_ref;
        if (command.move_mode == UAVCommand::TRAJECTORY) {
          target.velocity = vector_from(command.velocity_ref);
          target.acceleration = vector_from(command.acceleration_ref);
        }
        break;
      default:
        RCLCPP_WARN(get_logger(), "Unsupported Prometheus agent_cmd");
        return;
    }
    if (!target.position.allFinite() || !target.velocity.allFinite() ||
      !target.acceleration.allFinite() || !std::isfinite(target.yaw))
    {
      RCLCPP_WARN(get_logger(), "Ignoring nonfinite position command");
      return;
    }
    if (!reference_) {
      last_update_ = now;
    }
    if (command.command_id != 0) {
      last_command_id_ = command.command_id;
    }
    reference_ = target;
  }

  void update()
  {
    if (!reference_) {
      return;
    }
    const auto now_steady = Clock::now();
    if (!state_is_fresh(now_steady)) {
      RCLCPP_WARN(get_logger(), "Flight state timed out. Cleared position target");
      clear_target();
      return;
    }
    const double dt_s = std::chrono::duration<double>(now_steady - last_update_).count();
    last_update_ = now_steady;
    const auto target = pid_.update(*state_, *reference_, dt_s);
    if (!std::isfinite(target.roll) || !std::isfinite(target.pitch) ||
      !std::isfinite(target.yaw) || !std::isfinite(target.throttle))
    {
      RCLCPP_WARN(get_logger(), "Position PID produced an invalid attitude. Cleared position target");
      clear_target();
      return;
    }

    prometheus_msgs::msg::AttitudeTarget attitude;
    attitude.header.stamp = now();
    attitude.header.frame_id = "world";
    attitude.roll = target.roll;
    attitude.pitch = target.pitch;
    attitude.yaw = target.yaw;
    attitude.throttle = target.throttle;
    attitude.command_id = last_command_id_;
    attitude_pub_->publish(attitude);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = attitude.header;
    pose.pose.position.x = reference_->position.x();
    pose.pose.position.y = reference_->position.y();
    pose.pose.position.z = reference_->position.z();
    pose.pose.orientation.z = std::sin(reference_->yaw * 0.5);
    pose.pose.orientation.w = std::cos(reference_->yaw * 0.5);
    target_pub_->publish(pose);
  }

  PositionPid pid_;
  double state_timeout_s_;
  double takeoff_height_;
  std::optional<State> state_;
  std::optional<Reference> reference_;
  Clock::time_point state_received_{};
  Clock::time_point last_update_{};
  uint32_t last_command_id_{0};
  bool armed_{false};
  bool airborne_{false};
  Clock::time_point landed_received_{};
  rclcpp::Subscription<UAVState>::SharedPtr state_sub_;
  rclcpp::Subscription<UAVCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<AttitudeTarget>::SharedPtr applied_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr landed_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr thrust_gain_pub_;
  rclcpp::Publisher<prometheus_msgs::msg::AttitudeTarget>::SharedPtr attitude_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace prometheus_pid

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<prometheus_pid::PositionController>());
  rclcpp::shutdown();
  return 0;
}
