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

#include "depth_hold/depth_controller.hpp"

#include <algorithm>
#include <cmath>

namespace depth_hold
{

DepthController::DepthController(const DepthGains & gains)
: gains_(gains)
{}

void DepthController::reset()
{
  has_target_ = false;
  holding_ = false;
  integral_ = 0.0;
  has_last_ = false;
  speed_ = 0.0;
}

double DepthController::update(double t, double z, double pilot_heave, bool enabled)
{
  // Vertical speed from successive readings, low-pass filtered: the depth sensor is noisy
  double dt = 0.0;
  if (has_last_ && t > last_t_) {
    dt = t - last_t_;
    const double raw = (z - last_z_) / dt;
    const double alpha = dt / (gains_.derivative_tau + dt);
    speed_ += alpha * (raw - speed_);
  }
  has_last_ = true;
  last_t_ = t;
  last_z_ = z;

  // The pilot is moving vertically, or hold is off: pass them through and follow the ROV
  if (!enabled || std::abs(pilot_heave) > gains_.pilot_deadband) {
    target_ = z;
    has_target_ = true;
    holding_ = false;
    if (!enabled) {
      integral_ = 0.0;
    }
    return pilot_heave;
  }
  if (!has_target_) {
    target_ = z;
    has_target_ = true;
  }
  holding_ = true;

  const double error = target_ - z;  // positive: the ROV is below the target, so push up
  const double unclamped = gains_.kp * error + integral_ - gains_.kd * speed_;
  const double out = std::clamp(unclamped, -gains_.max_force, gains_.max_force);

  // Anti-windup: integrate only when not saturated, or when integrating would pull out of saturation
  if (dt > 0.0 && (out == unclamped || (unclamped > out) != (error > 0.0))) {
    integral_ = std::clamp(integral_ + gains_.ki * error * dt, -gains_.integral_limit, gains_.integral_limit);
  }
  return out;
}

}  // namespace depth_hold
