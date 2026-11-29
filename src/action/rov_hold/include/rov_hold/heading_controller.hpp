// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

namespace rov_hold
{

/// Tuning for HeadingController. Torque in N*m, angles in rad, rates in rad/s, times in s.
struct HeadingGains
{
  double kp{4.0};  // N*m per rad of heading error
  double ki{0.5};  // N*m per rad*s: learns a steady turning disturbance (tether pull, a lopsided thruster)
  double kd{2.0};  // N*m per rad/s of yaw rate (damping)
  double max_torque{10.0};  // the controller's yaw torque is clamped to +-this
  double integral_limit{3.0};  // the integral term alone never exceeds +-this, in N*m
  double pilot_deadband{0.2};  // a pilot yaw torque above this (N*m) means "I'm turning"
};

/**
 * @brief Holds the ROV's heading by choosing the yaw torque; the pilot can still turn it.
 *
 * The heading comes from integrating the gyro's yaw rate (the ROV has no compass that works near a steel-reinforced
 * pool), so it drifts slowly with gyro bias; that is fine for holding a direction for a task, not for navigating.
 * Like DepthController: the pilot's yaw passes through while they turn and the target follows; letting go holds the
 * heading at that moment. PID on the wrapped heading error, D on the measured yaw rate, anti-windup. No ROS in here.
 */
class HeadingController
{
public:
  explicit HeadingController(const HeadingGains & gains = {});

  /// Yaw torque (N*m) for a gyro reading `yaw_rate` at time `t`, given the pilot's yaw request.
  double update(double t, double yaw_rate, double pilot_yaw, bool enabled);

  /// The integrated heading (rad, wrapped to [-pi, pi]), from the first reading.
  double heading() const
  {
    return heading_;
  }

  bool holding() const
  {
    return holding_;
  }

  double target() const
  {
    return target_;
  }

  /// Wraps an angle to [-pi, pi].
  static double wrap(double a);

private:
  HeadingGains gains_;
  bool holding_{false};
  double target_{0.0};
  double heading_{0.0};
  double integral_{0.0};
  bool has_last_{false};
  double last_t_{0.0};
};

}  // namespace rov_hold
