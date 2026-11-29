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

// Data types for 6-DoF thrust allocation, from Kenley's "6-Thruster Vectored ROV Control &
// 6-DoF Thruster Allocation" (Nov 2026), section 2.
//
// One change from the document: the thruster count is dynamic instead of a fixed 6, so the same
// code runs Mech's current 4-thruster frame or the planned 6-thruster one from config alone.

#ifndef ROV_THRUST_ALLOCATOR__ROV_CONTROL_TYPES_HPP_
#define ROV_THRUST_ALLOCATOR__ROV_CONTROL_TYPES_HPP_

#include <Eigen/Dense>

#include <cstdint>
#include <string>
#include <vector>

namespace rov_control
{

constexpr int kNumDoF = 6;  // [Surge, Sway, Heave, Roll, Pitch, Yaw]

using Vector6d = Eigen::Matrix<double, kNumDoF, 1>;
using Matrix6Xd = Eigen::Matrix<double, kNumDoF, Eigen::Dynamic>;
using MatrixX6d = Eigen::Matrix<double, Eigen::Dynamic, kNumDoF>;

// 1. Desired 6-DoF body-frame forces and torques (base_link: x forward, y left, z up).
struct Wrench6DoF
{
  double fx = 0.0;  // Surge (N)
  double fy = 0.0;  // Sway (N)
  double fz = 0.0;  // Heave (N)
  double tx = 0.0;  // Roll torque (Nm)
  double ty = 0.0;  // Pitch torque (Nm)
  double tz = 0.0;  // Yaw torque (Nm)

  Vector6d toEigen() const
  {
    Vector6d v;
    v << fx, fy, fz, tx, ty, tz;
    return v;
  }
};

// 2. Pose and limits of one thruster in the body frame.
struct ThrusterSpec
{
  std::string name;
  Eigen::Vector3d position;     // [x, y, z] offset from the centre of gravity (m)
  Eigen::Vector3d orientation;  // Direction the thruster pushes the vehicle at positive command
  double max_forward_thrust;    // Max positive thrust (N)
  double max_reverse_thrust;    // Max negative thrust (N, stored as a positive magnitude)
  std::string group = "all";    // Desaturation group, used only with per-group desaturation
};

// 3. Normalized command output for the ESCs / hardware interface.
struct ThrusterCommand
{
  std::vector<double> normalized_thrust;  // Clamped [-1.0, 1.0]
  std::vector<uint16_t> pwm_us;           // Mapped [1100, 1900] us
  bool is_saturated = false;
};

}  // namespace rov_control

#endif  // ROV_THRUST_ALLOCATOR__ROV_CONTROL_TYPES_HPP_
