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

// Checks Kenley's thrust allocation against the table in his doc: which thrusters move for each
// DoF, with what share, and that the result really produces the commanded wrench.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "rov_thrust_allocator/thrust_allocator.hpp"

using rov_control::Desaturation;
using rov_control::ThrustAllocator;
using rov_control::ThrusterSpec;
using rov_control::Wrench6DoF;

namespace
{

const double s45 = std::sqrt(2.0) / 2.0;

// The geometry from section 4 of the doc (same as config/thrusters.yaml).
std::vector<ThrusterSpec> kenleyLayout(bool with_verticals = true)
{
  std::vector<ThrusterSpec> specs = {
    {"T1_front_left", {0.25, 0.20, 0.0}, {s45, -s45, 0.0}, 40.0, 32.0, "horizontal"},
    {"T2_front_right", {0.25, -0.20, 0.0}, {s45, s45, 0.0}, 40.0, 32.0, "horizontal"},
    {"T3_rear_left", {-0.25, 0.20, 0.0}, {-s45, -s45, 0.0}, 40.0, 32.0, "horizontal"},
    {"T4_rear_right", {-0.25, -0.20, 0.0}, {-s45, s45, 0.0}, 40.0, 32.0, "horizontal"},
  };
  if (with_verticals) {
    specs.push_back({"T5_vert_left", {0.0, 0.18, 0.0}, {0.0, 0.0, 1.0}, 40.0, 32.0, "vertical"});
    specs.push_back({"T6_vert_right", {0.0, -0.18, 0.0}, {0.0, 0.0, 1.0}, 40.0, 32.0, "vertical"});
  }
  return specs;
}

// Thrust in newtons that the normalized command asks of each thruster.
Eigen::VectorXd forces(const std::vector<ThrusterSpec> & specs, const std::vector<double> & norm)
{
  Eigen::VectorXd f(specs.size());
  for (size_t i = 0; i < specs.size(); ++i) {
    f[i] = norm[i] * (norm[i] >= 0 ? specs[i].max_forward_thrust : specs[i].max_reverse_thrust);
  }
  return f;
}

void expectWrench(const ThrustAllocator & a, const std::vector<ThrusterSpec> & specs, const Wrench6DoF & w)
{
  auto got = a.wrenchFor(forces(specs, a.compute(w).normalized_thrust));
  auto want = w.toEigen();
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(got[i], want[i], 1e-6) << "DoF " << i;
  }
}

}  // namespace

// The doc says rank 4 (roll and pitch passive). With T5/T6 off the centreline, roll is
// controllable too, so the rank is 5 and only pitch is passive.
TEST(ThrustAllocator, SixThrusterLayoutControlsFiveDoF)
{
  ThrustAllocator a(kenleyLayout());
  EXPECT_EQ(a.rank(), 5);
}

TEST(ThrustAllocator, FourThrusterLayoutControlsSurgeSwayYaw)
{
  ThrustAllocator a(kenleyLayout(false));
  EXPECT_EQ(a.rank(), 3);
}

TEST(ThrustAllocator, SurgeUsesTheFourVectoredThrustersEqually)
{
  auto specs = kenleyLayout();
  ThrustAllocator a(specs);
  auto u = forces(specs, a.compute({20.0, 0, 0, 0, 0, 0}).normalized_thrust);
  // Each vectored thruster gives 1/sqrt(2) of its thrust along x: 4 * F * 0.707 = 20 N.
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(std::abs(u[i]), 20.0 / (4 * s45), 1e-9);
  }
  EXPECT_GT(u[0], 0);  // front thrusters push forward along +direction
  EXPECT_GT(u[1], 0);
  EXPECT_LT(u[2], 0);  // rear thrusters point backward, so they run reversed
  EXPECT_LT(u[3], 0);
  EXPECT_NEAR(u[4], 0, 1e-9);
  EXPECT_NEAR(u[5], 0, 1e-9);
  expectWrench(a, specs, {20.0, 0, 0, 0, 0, 0});
}

TEST(ThrustAllocator, HeaveSplitsEvenlyOverTheVerticals)
{
  auto specs = kenleyLayout();
  ThrustAllocator a(specs);
  auto u = forces(specs, a.compute({0, 0, 30.0, 0, 0, 0}).normalized_thrust);
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(u[i], 0, 1e-9);
  }
  EXPECT_NEAR(u[4], 15.0, 1e-9);
  EXPECT_NEAR(u[5], 15.0, 1e-9);
}

TEST(ThrustAllocator, SwayAndYawProduceTheCommandedWrench)
{
  auto specs = kenleyLayout();
  ThrustAllocator a(specs);
  expectWrench(a, specs, {0, 15.0, 0, 0, 0, 0});
  expectWrench(a, specs, {0, 0, 0, 0, 0, 3.0});
  expectWrench(a, specs, {10.0, -8.0, 12.0, 0, 0, -2.0});
}

TEST(ThrustAllocator, RollIsActuatedByTheVerticalsAndPitchIsDropped)
{
  auto specs = kenleyLayout();
  ThrustAllocator a(specs);
  auto u = forces(specs, a.compute({0, 0, 0, 1.0, 1.0, 0}).normalized_thrust);
  EXPECT_NEAR(u[4], -u[5], 1e-9);  // differential on T5/T6
  auto w = a.wrenchFor(u);
  EXPECT_NEAR(w[3], 1.0, 1e-9);  // roll achieved
  EXPECT_NEAR(w[4], 0.0, 1e-9);  // pitch unreachable: no thruster makes it
}

TEST(ThrustAllocator, SaturationKeepsTheDirection)
{
  auto specs = kenleyLayout();
  ThrustAllocator a(specs);
  auto cmd = a.compute({500.0, 200.0, 0, 0, 0, 0});
  EXPECT_TRUE(cmd.is_saturated);
  double peak = 0;
  for (double n : cmd.normalized_thrust) {
    peak = std::max(peak, std::abs(n));
  }
  EXPECT_NEAR(peak, 1.0, 1e-9);
  auto w = a.wrenchFor(forces(specs, cmd.normalized_thrust));
  EXPECT_NEAR(w[1] / w[0], 200.0 / 500.0, 0.05);
}

TEST(ThrustAllocator, GlobalDesaturationAlsoWeakensHeave)
{
  auto specs = kenleyLayout();
  ThrustAllocator global(specs, Desaturation::kGlobal);
  ThrustAllocator per_group(specs, Desaturation::kPerGroup);
  Wrench6DoF hard_yaw_and_dive{0, 0, -40.0, 0, 0, 100.0};
  double heave_global = global.wrenchFor(forces(specs, global.compute(hard_yaw_and_dive).normalized_thrust))[2];
  double heave_group = per_group.wrenchFor(forces(specs, per_group.compute(hard_yaw_and_dive).normalized_thrust))[2];
  EXPECT_GT(heave_global, -40.0 + 1.0);  // diving thrust lost to the yaw saturation
  EXPECT_NEAR(heave_group, -40.0, 1e-6);
}

TEST(ThrustAllocator, PwmIsLinearAroundNeutral)
{
  ThrustAllocator a(kenleyLayout());
  auto cmd = a.compute({});
  for (auto p : cmd.pwm_us) {
    EXPECT_EQ(p, 1500);
  }
  cmd = a.compute({0, 0, 1000.0, 0, 0, 0});
  EXPECT_EQ(cmd.pwm_us[4], 1900);
  EXPECT_EQ(cmd.pwm_us[5], 1900);
}
