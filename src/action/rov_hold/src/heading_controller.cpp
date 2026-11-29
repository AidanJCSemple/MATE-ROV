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

#include "rov_hold/heading_controller.hpp"

#include <algorithm>
#include <cmath>

namespace rov_hold
{

HeadingController::HeadingController(const HeadingGains & gains)
: gains_(gains)
{}

double HeadingController::wrap(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

double HeadingController::update(double t, double yaw_rate, double pilot_yaw, bool enabled)
{
  // Dead reckoning: integrate the gyro (level ROV, so body yaw rate = heading rate)
  double dt = 0.0;
  if (has_last_ && t > last_t_) {
    dt = t - last_t_;
    heading_ = wrap(heading_ + yaw_rate * dt);
  }
  has_last_ = true;
  last_t_ = t;

  if (!enabled || std::abs(pilot_yaw) > gains_.pilot_deadband) {
    target_ = heading_;
    holding_ = false;
    if (!enabled) {
      integral_ = 0.0;
    }
    return pilot_yaw;
  }
  if (!holding_) {
    target_ = heading_;
    holding_ = true;
  }

  const double error = wrap(target_ - heading_);  // positive: turned right of the target, so turn left
  const double unclamped = gains_.kp * error + integral_ - gains_.kd * yaw_rate;
  const double out = std::clamp(unclamped, -gains_.max_torque, gains_.max_torque);
  if (dt > 0.0 && (out == unclamped || (unclamped > out) != (error > 0.0))) {
    integral_ = std::clamp(integral_ + gains_.ki * error * dt, -gains_.integral_limit, gains_.integral_limit);
  }
  return out;
}

}  // namespace rov_hold
