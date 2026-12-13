// SPDX-License-Identifier: Apache-2.0

#include "prometheus_pid/position_pid.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace prometheus_pid
{
namespace
{

const State level_hover{
  Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), 0.0, true};

Reference acceleration_reference(const Eigen::Vector3d & acceleration, double yaw)
{
  return {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), acceleration, yaw};
}

Eigen::Vector3d thrust_axis(const AttitudeTarget & command)
{
  const auto rotation =
    Eigen::AngleAxisd(command.yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(command.pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(command.roll, Eigen::Vector3d::UnitX());
  return rotation * Eigen::Vector3d::UnitZ();
}

TEST(PositionPid, DiagonalTiltLimitPreservesThrustDirectionAcrossHeadings)
{
  Gains gains;
  gains.tilt_max_rad = 0.2;
  PositionPid pid(gains);
  const double horizontal = std::sin(gains.tilt_max_rad);
  const Eigen::Vector3d expected{0.6 * horizontal, 0.8 * horizontal, std::cos(gains.tilt_max_rad)};
  for (double yaw : {0.0, 1.15, -2.8}) {
    const auto target = pid.update(level_hover, acceleration_reference({6.0, 8.0, 0.0}, yaw), 0.02);
    EXPECT_NEAR((thrust_axis(target) - expected).norm(), 0.0, 1e-12);
    EXPECT_NEAR(target.yaw, yaw, 1e-12);
  }
}

TEST(PositionPid, NonpositiveVerticalForceKeepsThrustUpright)
{
  PositionPid pid(Gains{});
  const auto target = pid.update(level_hover, acceleration_reference({4.0, 2.0, -25.0}, 0.7), 0.02);
  EXPECT_NEAR((thrust_axis(target) - Eigen::Vector3d::UnitZ()).norm(), 0.0, 1e-12);
  EXPECT_NEAR(target.yaw, 0.7, 1e-12);
  EXPECT_GT(target.throttle, 0.0);
}

TEST(PositionPid, OnlyUsesClosestDelayedCommandOnceAndRejectsOutliers)
{
  Gains gains;
  gains.adaptive_thrust = true;
  PositionPid pid(gains);
  const double initial = pid.thrust_to_acceleration();
  pid.record_applied_throttle(1.00, 0.8);
  pid.record_applied_throttle(1.01, 0.5);
  EXPECT_FALSE(pid.observe_acceleration(1.02, 11.0));
  EXPECT_DOUBLE_EQ(pid.thrust_to_acceleration(), initial);
  ASSERT_TRUE(pid.observe_acceleration(1.05, 11.0));
  const double after_match = pid.thrust_to_acceleration();
  EXPECT_GT(after_match, initial);
  EXPECT_FALSE(pid.observe_acceleration(1.05, 11.0));  // duplicate IMU sample
  EXPECT_FALSE(pid.observe_acceleration(1.06, 11.0));  // already used this throttle
  pid.record_applied_throttle(1.10, 0.5);
  EXPECT_FALSE(pid.observe_acceleration(1.14, 1.0));  // implausible residual
  pid.record_applied_throttle(1.20, static_cast<float>(0.1));  // MAVLink lower rail
  EXPECT_FALSE(pid.observe_acceleration(1.24, 2.0));
  pid.record_applied_throttle(1.30, 1.0);
  EXPECT_FALSE(pid.observe_acceleration(1.34, 19.0));
  EXPECT_DOUBLE_EQ(pid.thrust_to_acceleration(), after_match);
}

TEST(PositionPid, RepeatedMatchedSamplesRecoverKnownThrustCoefficient)
{
  Gains gains;
  gains.adaptive_thrust = true;
  PositionPid pid(gains);
  constexpr double coefficient = 22.0;
  for (int i = 0; i < 350; ++i) {
    const double stamp = 1.0 + 0.1 * i;
    const double throttle = (i % 2 == 0) ? 0.45 : 0.55;
    pid.record_applied_throttle(stamp, throttle);
    ASSERT_TRUE(pid.observe_acceleration(stamp + gains.thrust_delay_s, coefficient * throttle));
  }
  EXPECT_NEAR(pid.thrust_to_acceleration(), coefficient, 0.05);
}

TEST(PositionPid, FixedModelIgnoresThrustAndImuSamples)
{
  Gains gains;
  gains.hover_throttle = 0.47;
  PositionPid pid(gains);
  const double initial = pid.thrust_to_acceleration();
  pid.record_applied_throttle(1.0, 0.5);
  EXPECT_FALSE(pid.observe_acceleration(1.04, 11.0));
  EXPECT_DOUBLE_EQ(pid.thrust_to_acceleration(), initial);
  const auto target = pid.update(level_hover, acceleration_reference(Eigen::Vector3d::Zero(), 0.0), 0.02);
  EXPECT_NEAR(target.throttle, gains.hover_throttle, 1e-12);
}

}  // namespace
}  // namespace prometheus_pid
