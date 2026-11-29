# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The ROV's thrusters in the sim, read from rov_thrust_allocator's config/thrusters.yaml.

The allocator and the sim share that one file, so the sim's thrusters are always where the
allocator thinks they are. Positions in the file are from the centre of gravity, so they are
shifted by the centre of mass to place them in base_link.

Each thruster becomes a small propeller link on a revolute joint, driven by Gazebo's Thruster
system, which takes a thrust command in newtons on /model/<model>/joint/<name>_joint/cmd_thrust.

Plain Python with no ROS imports, so it can be unit tested and run anywhere.
"""

import math
from dataclasses import dataclass

import yaml

PWM_NEUTRAL = 1500.0
PWM_RANGE = 400.0

# Thruster system parameters. They only set how fast the propeller spins for a given thrust
# (F = Ct * rho * w^2 * D^4); the force applied is the command. Z80: ~76 mm propeller, and these
# give ~4,500 rpm at 40 N, near the Z80's 170 KV x 24 V.
PROPELLER_DIAMETER = 0.076
THRUST_COEFFICIENT = 0.004422


@dataclass
class Thruster:
    name: str
    position: tuple  # from the centre of gravity, base_link axes (m)
    direction: tuple  # unit vector the vehicle is pushed along at positive thrust
    max_forward: float  # N
    max_reverse: float  # N, positive magnitude
    group: str = "all"

    @property
    def joint(self):
        return f"{self.name}_joint"

    def topic(self, model="rov"):
        return f"/model/{model}/joint/{self.joint}/cmd_thrust"

    def force_from_pwm(self, pwm_us):
        """Thrust (N) for an ESC pulse width, inverting the allocator's linear PWM map.

        Linear, like the allocator, until we have the Z80's measured thrust curve.
        """
        norm = max(-1.0, min(1.0, (float(pwm_us) - PWM_NEUTRAL) / PWM_RANGE))
        return norm * (self.max_forward if norm >= 0 else self.max_reverse)


def load(path, node="thrust_allocator_node"):
    """Thrusters from an allocator parameter file, in the order of thruster_names."""
    with open(path) as f:
        params = yaml.safe_load(f)[node]["ros__parameters"]
    thrusters = []
    for name in params["thruster_names"]:
        t = params[name]
        d = [float(x) for x in t["direction"]]
        n = math.sqrt(sum(x * x for x in d))
        thrusters.append(
            Thruster(
                name=name,
                position=tuple(float(x) for x in t["position"]),
                direction=tuple(x / n for x in d),
                max_forward=float(t["max_forward_thrust"]),
                max_reverse=float(t["max_reverse_thrust"]),
                group=t.get("group", "all"),
            )
        )
    return thrusters


def in_base_link(thruster, com):
    """Thruster position in base_link: the file gives it from the centre of gravity."""
    return tuple(thruster.position[i] + com[i] for i in range(3))


def sdf(thrusters, com, model="rov", water_density=1000.0):
    """Propeller links, joints and Thruster systems for the <model> element."""
    parts = []
    for t in thrusters:
        pos = " ".join(f"{x:.6g}" for x in in_base_link(t, com))
        axis = " ".join(f"{x:.6g}" for x in t.direction)
        parts.append(
            f"""
  <link name="{t.name}">
    <pose relative_to="base_link">{pos} 0 0 0</pose>
    <inertial>
      <mass>0.001</mass>
      <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
    </inertial>
  </link>
  <joint name="{t.joint}" type="revolute">
    <parent>base_link</parent>
    <child>{t.name}</child>
    <axis>
      <xyz>{axis}</xyz>
      <limit><lower>-1e16</lower><upper>1e16</upper><effort>-1</effort><velocity>-1</velocity></limit>
    </axis>
  </joint>
  <plugin filename="gz-sim-thruster-system" name="gz::sim::systems::Thruster">
    <namespace>{model}</namespace>
    <joint_name>{t.joint}</joint_name>
    <fluid_density>{water_density}</fluid_density>
    <propeller_diameter>{PROPELLER_DIAMETER}</propeller_diameter>
    <thrust_coefficient>{THRUST_COEFFICIENT}</thrust_coefficient>
    <velocity_control>true</velocity_control>
    <max_thrust_cmd>{t.max_forward}</max_thrust_cmd>
    <min_thrust_cmd>{-t.max_reverse}</min_thrust_cmd>
  </plugin>"""
        )
    return "".join(parts)


def bridge_entries(thrusters, model="rov"):
    """ros_gz_bridge entries that carry each thrust command (std_msgs/Float64, N) to Gazebo."""
    return [
        {
            "ros_topic_name": t.topic(model),
            "gz_topic_name": t.topic(model),
            "ros_type_name": "std_msgs/msg/Float64",
            "gz_type_name": "gz.msgs.Double",
            "direction": "ROS_TO_GZ",
        }
        for t in thrusters
    ]
