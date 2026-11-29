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

/// Tuning for DepthController. Forces in N, depths as z in m (up positive, surface 0), times in s.
struct DepthGains
{
  double kp{60.0};  // N per m of depth error
  double ki{10.0};  // N per m*s: learns the steady push buoyancy needs
  double kd{40.0};  // N per m/s of vertical speed (damping)
  double max_force{60.0};  // the controller's heave is clamped to +-this
  double integral_limit{20.0};  // the integral term alone never exceeds +-this, in N
  double derivative_tau{0.3};  // low-pass time constant on the measured vertical speed
  double pilot_deadband{0.5};  // a pilot heave above this (N) means "I'm moving vertically"
};

/**
 * @brief Holds the ROV at a depth by choosing the heave force; the pilot can still move it up and down.
 *
 * While the pilot commands heave, their heave passes straight through and the target follows the ROV. When they let
 * go, the depth at that moment becomes the target and a PID holds it: P on the depth error, I to learn the push the
 * ROV's buoyancy needs, D on the measured vertical speed (not the error, so a new target doesn't kick). The integral
 * stops growing while the output is saturated (anti-windup). No ROS in here, so it can be unit tested.
 */
class DepthController
{
public:
  explicit DepthController(const DepthGains & gains = {});

  /// Heave force (N) for the latest depth reading `z` at time `t`, given the pilot's heave request.
  /// With `enabled` false it only passes the pilot through and keeps tracking the ROV's depth.
  double update(double t, double z, double pilot_heave, bool enabled);

  /// Forget the target and integral, e.g. after the depth sensor went quiet.
  void reset();

  bool has_target() const
  {
    return has_target_;
  }

  double target() const
  {
    return target_;
  }

  bool holding() const
  {
    return holding_;
  }

private:
  DepthGains gains_;
  bool has_target_{false};
  bool holding_{false};
  double target_{0.0};
  double integral_{0.0};
  bool has_last_{false};
  double last_t_{0.0};
  double last_z_{0.0};
  double speed_{0.0};  // filtered vertical speed, m/s
};

}  // namespace rov_hold
