// Copyright 2022 AMOVLAB
// SPDX-License-Identifier: Apache-2.0
// Adapted from Prometheus pos_controller_PID.h. See UPSTREAM.md.

#include "prometheus_pid/position_pid.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace prometheus_pid
{
namespace
{

constexpr double gravity_m_s2 = 9.8;
constexpr double min_throttle = 0.1;
constexpr double max_throttle = 1.0;
constexpr double forgetting_factor = 0.998;
constexpr std::size_t max_buffered_commands = 128;

}  // namespace

PositionPid::PositionPid(Gains gains)
: gains_(gains),
  nominal_thrust_to_acceleration_(gravity_m_s2 / gains.hover_throttle),
  thrust_to_acceleration_(nominal_thrust_to_acceleration_)
{
}

void PositionPid::reset()
{
  integral_.setZero();
}

void PositionPid::record_applied_throttle(double stamp_s, double throttle)
{
  if (!gains_.adaptive_thrust || !std::isfinite(stamp_s) || !std::isfinite(throttle) ||
    throttle < min_throttle || throttle > max_throttle ||
    (latest_throttle_stamp_ && stamp_s <= *latest_throttle_stamp_))
  {
    return;
  }
  latest_throttle_stamp_ = stamp_s;
  thrust_samples_.push_back({stamp_s, throttle});
  if (thrust_samples_.size() > max_buffered_commands) {
    thrust_samples_.pop_front();
  }
}

bool PositionPid::observe_acceleration(double stamp_s, double body_accel_z)
{
  if (!gains_.adaptive_thrust || !std::isfinite(stamp_s) || !std::isfinite(body_accel_z) ||
    body_accel_z <= 0.0 || body_accel_z > 2.0 * gravity_m_s2 ||
    (latest_acceleration_stamp_ && stamp_s <= *latest_acceleration_stamp_))
  {
    return false;
  }
  latest_acceleration_stamp_ = stamp_s;

  // 从 IMU 时间回推推力响应延迟，在容差内选最近的已发送油门。每条油门记录最多配对一次。
  const double command_stamp = stamp_s - gains_.thrust_delay_s;
  const double tolerance = gains_.thrust_sample_tolerance_s;
  while (!thrust_samples_.empty() && thrust_samples_.front().stamp_s < command_stamp - tolerance) {
    thrust_samples_.pop_front();
  }
  auto nearest = thrust_samples_.end();
  double nearest_error = tolerance;
  for (auto sample = thrust_samples_.begin(); sample != thrust_samples_.end(); ++sample) {
    if (sample->stamp_s > std::min(stamp_s, command_stamp + tolerance)) {
      break;
    }
    const double error = std::abs(sample->stamp_s - command_stamp);
    if (error <= nearest_error) {
      nearest = sample;
      nearest_error = error;
    }
  }
  if (nearest == thrust_samples_.end()) {
    return false;
  }

  const double throttle = nearest->throttle;
  thrust_samples_.erase(thrust_samples_.begin(), std::next(nearest));
  const double predicted_acceleration = throttle * thrust_to_acceleration_;
  const double innovation = body_accel_z - predicted_acceleration;
  // MAVLink 用 float32 编码归一化油门，下限也按线上精度比较，以便排除饱和样本。
  if (throttle <= static_cast<float>(min_throttle) || throttle >= max_throttle ||
    std::abs(innovation) > 0.4 * gravity_m_s2)
  {
    return false;
  }

  // 用标量递推最小二乘估计 f_z ≈ k·u 的系数 k，u 取配对的油门，f_z 取 IMU 比力。
  const double denominator = forgetting_factor + thrust_covariance_ * throttle * throttle;
  const double gain = thrust_covariance_ * throttle / denominator;
  thrust_to_acceleration_ = std::clamp(
    thrust_to_acceleration_ + gain * innovation,
    0.5 * nominal_thrust_to_acceleration_,
    2.0 * nominal_thrust_to_acceleration_);
  thrust_covariance_ /= denominator;
  return true;
}

void PositionPid::clear_thrust_samples()
{
  thrust_samples_.clear();
  latest_throttle_stamp_.reset();
  latest_acceleration_stamp_.reset();
}

double PositionPid::thrust_to_acceleration() const
{
  return thrust_to_acceleration_;
}

AttitudeTarget PositionPid::update(const State & state, const Reference & reference, double dt_s)
{
  Eigen::Vector3d position_error = reference.position - state.position;
  Eigen::Vector3d velocity_error = reference.velocity - state.velocity;
  if (!reference.velocity.isZero(0.0)) {
    reset();
  }

  // 仅在 OFFBOARD 且靠近目标时逐轴积分。某轴离开误差窗口时清零该轴，避免积累大偏差。
  const Eigen::Vector3d integration_start_error{0.2, 0.2, 0.5};
  for (int axis = 0; axis < 3; ++axis) {
    position_error[axis] = std::clamp(position_error[axis], -3.0, 3.0);
    velocity_error[axis] = std::clamp(velocity_error[axis], -3.0, 3.0);
    if (state.offboard && std::abs(position_error[axis]) < integration_start_error[axis]) {
      const double limit = gains_.integral_max[axis];
      integral_[axis] = std::clamp(
        integral_[axis] + position_error[axis] * dt_s, -limit, limit);
    } else {
      integral_[axis] = 0.0;
    }
  }

  // 在世界系叠加轨迹加速度前馈和位置、速度、积分反馈，再加上抵消重力所需的向上推力。
  const Eigen::Vector3d desired_acceleration =
    reference.acceleration + gains_.kp.cwiseProduct(position_error) +
    gains_.kv.cwiseProduct(velocity_error) + gains_.ki.cwiseProduct(integral_);
  const double hover_force = gains_.mass_kg * gravity_m_s2;
  const double minimum_vertical_force = 0.5 * hover_force;
  Eigen::Vector3d force = gains_.mass_kg * desired_acceleration;
  force.z() += hover_force;
  if (force.z() <= 1e-9) {
    force = Eigen::Vector3d{0.0, 0.0, minimum_vertical_force};
  } else {
    force *= std::clamp(force.z(), minimum_vertical_force, 2.0 * hover_force) / force.z();
  }
  // 一起缩放水平合力的两个分量，使合力与竖直方向的夹角满足总倾角限制。
  const double horizontal_limit = force.z() * std::tan(gains_.tilt_max_rad);
  const double horizontal_force = std::hypot(force.x(), force.y());
  if (horizontal_force > horizontal_limit) {
    force.head<2>() *= horizontal_limit / horizontal_force;
  }

  // 目标机体 +Z 沿期望合力，+X 的水平投影沿目标航向。叉乘得到右手机体系的三个轴。
  const Eigen::Vector3d body_z = force.normalized();
  const Eigen::Vector3d heading_left{-std::sin(reference.yaw), std::cos(reference.yaw), 0.0};
  const Eigen::Vector3d body_x = heading_left.cross(body_z).normalized();
  const Eigen::Vector3d body_y = body_z.cross(body_x);
  // 姿态尚在跟踪时，油门按期望合力在当前机体 +Z 上的投影计算。
  const double body_thrust = force.dot(state.attitude * Eigen::Vector3d::UnitZ());
  const double throttle = std::clamp(
    body_thrust / (gains_.mass_kg * thrust_to_acceleration_), min_throttle, max_throttle);
  return {
    std::atan2(body_y.z(), body_z.z()),
    std::atan2(-body_x.z(), std::hypot(body_x.x(), body_x.y())),
    std::atan2(body_x.y(), body_x.x()),
    throttle
  };
}

}  // namespace prometheus_pid
