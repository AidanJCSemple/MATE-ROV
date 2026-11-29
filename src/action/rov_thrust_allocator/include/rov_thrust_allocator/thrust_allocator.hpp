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

// Thruster allocation matrix and saturation solver, from Kenley's allocation strategy, section 3.
//
// Each thruster's column in B is [u; r x u]: its unit push direction and the torque it makes
// about the centre of gravity. The commanded wrench is solved with the SVD pseudoinverse of B,
// which also handles DoFs the layout cannot reach (pitch, for the 4 + 2 layout).
//
// Two additions to the document, both off unless configured:
// - Desaturation::kPerGroup scales each group (e.g. horizontal, vertical) on its own, so a
//   saturated yaw doesn't also weaken heave. The default, kGlobal, is the document's behaviour.
// - rank() reports how many DoFs the layout can actually control.

#ifndef ROV_THRUST_ALLOCATOR__THRUST_ALLOCATOR_HPP_
#define ROV_THRUST_ALLOCATOR__THRUST_ALLOCATOR_HPP_

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "rov_thrust_allocator/rov_control_types.hpp"

namespace rov_control
{

enum class Desaturation
{
  kGlobal,   // Kenley's document: one scale factor for every thruster
  kPerGroup  // one scale factor per ThrusterSpec::group
};

class ThrustAllocator
{
public:
  explicit ThrustAllocator(
    const std::vector<ThrusterSpec> & thrusters, Desaturation desaturation = Desaturation::kGlobal)
  : thrusters_(thrusters)
  , desaturation_(desaturation)
  {
    buildAllocationMatrix();
  }

  ThrusterCommand compute(const Wrench6DoF & desired_wrench) const
  {
    const int n = static_cast<int>(thrusters_.size());

    // 1. Solve u = B^+ * tau
    Eigen::VectorXd raw_forces = B_pinv_ * desired_wrench.toEigen();

    ThrusterCommand cmd;
    cmd.normalized_thrust.assign(n, 0.0);
    cmd.pwm_us.assign(n, kPwmNeutral);

    // 2. Normalize against asymmetric forward/reverse thruster limits
    for (int i = 0; i < n; ++i) {
      double limit = (raw_forces[i] >= 0.0) ? thrusters_[i].max_forward_thrust : thrusters_[i].max_reverse_thrust;
      cmd.normalized_thrust[i] = (limit > 1e-6) ? (raw_forces[i] / limit) : 0.0;
    }

    // 3. Proportional desaturation: preserve motion direction if any thruster exceeds 100%
    std::map<std::string, double> max_ratio;
    for (int i = 0; i < n; ++i) {
      double & r = max_ratio.try_emplace(groupOf(i), 1.0).first->second;
      r = std::max(r, std::abs(cmd.normalized_thrust[i]));
    }
    for (int i = 0; i < n; ++i) {
      double r = max_ratio[groupOf(i)];
      if (r > 1.0) {
        cmd.is_saturated = true;
        cmd.normalized_thrust[i] /= r;
      }
    }

    // 4. Convert normalized [-1.0, 1.0] to standard ESC PWM [1100, 1900] us
    for (int i = 0; i < n; ++i) {
      cmd.pwm_us[i] = static_cast<uint16_t>(std::round(kPwmNeutral + cmd.normalized_thrust[i] * kPwmRange));
    }
    return cmd;
  }

  const Matrix6Xd & allocationMatrix() const
  {
    return B_;
  }

  const MatrixX6d & pseudoInverse() const
  {
    return B_pinv_;
  }

  // Number of DoFs the layout can control (the rank of B).
  int rank() const
  {
    return rank_;
  }

  // The wrench the thrusters produce for given thrusts in newtons: B * u.
  Vector6d wrenchFor(const Eigen::VectorXd & forces) const
  {
    return B_ * forces;
  }

  static constexpr double kPwmNeutral = 1500.0;
  static constexpr double kPwmRange = 400.0;

private:
  std::string groupOf(int i) const
  {
    return desaturation_ == Desaturation::kGlobal ? std::string("all") : thrusters_[i].group;
  }

  void buildAllocationMatrix()
  {
    const int n = static_cast<int>(thrusters_.size());
    B_ = Matrix6Xd::Zero(kNumDoF, n);
    for (int i = 0; i < n; ++i) {
      const auto & t = thrusters_[i];
      Eigen::Vector3d dir = t.orientation.normalized();
      Eigen::Vector3d torque = t.position.cross(dir);
      B_.block<3, 1>(0, i) = dir;     // Linear force contribution [Fx, Fy, Fz]
      B_.block<3, 1>(3, i) = torque;  // Rotational torque contribution [Tx, Ty, Tz]
    }

    // Moore-Penrose pseudoinverse via SVD, zeroing small singular values (uncontrollable DoFs)
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(B_, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto & S = svd.singularValues();
    Eigen::MatrixXd S_pinv = Eigen::MatrixXd::Zero(n, kNumDoF);
    constexpr double kTolerance = 1e-5;
    rank_ = 0;
    for (int i = 0; i < S.size(); ++i) {
      if (S[i] > kTolerance) {
        S_pinv(i, i) = 1.0 / S[i];
        ++rank_;
      }
    }
    B_pinv_ = svd.matrixV() * S_pinv * svd.matrixU().transpose();
  }

  std::vector<ThrusterSpec> thrusters_;
  Desaturation desaturation_;
  Matrix6Xd B_;
  MatrixX6d B_pinv_;
  int rank_ = 0;
};

}  // namespace rov_control

#endif  // ROV_THRUST_ALLOCATOR__THRUST_ALLOCATOR_HPP_
