# Copyright 2026 Honu Robotics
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
"""
Headless Gazebo: the ArduPilot world gives ArduCopter what it needs.

No ArduPilot runs here, and its Gazebo plugin need not be installed: the
world loads without it and the quad sits there. What is checked is ours:
the IMU the plugin reads, in the axes it expects, and the bridge that takes
the plugin's one number per channel to the right motor.
"""

import os
from pathlib import Path
import re
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from conftest import launch_sim, make_cli, poll_until
import pytest

WORLD = Path(get_package_share_directory('x500_gazebo')) / 'worlds' / 'x500_ardupilot.sdf'
IMU = '/world/x500_ardupilot/model/x500/link/ardupilot_sensors/sensor/ardupilot_imu/imu'
# The joint turns this much slower than the rotor (rotorVelocitySlowdownSim).
SLOWDOWN = 10.0

# The bridge alone in a model, with two topics for its first actuator.
BRIDGE_WORLD = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="bridge_alone">
    <model name="dupes">
      <link name="link"/>
      <plugin filename="x500-motor-command-bridge-system"
              name="x500_gazebo::MotorCommandBridge">
        <command_topic actuator="0">/dupes/first</command_topic>
        <command_topic actuator="0">/dupes/second</command_topic>
        <command_topic actuator="1">/dupes/third</command_topic>
      </plugin>
    </model>
  </world>
</sdf>
"""

gz = make_cli('gz')


@pytest.fixture(scope='module')
def sim(request):
    """Start a headless gz server on an isolated partition; yield its env."""
    env = dict(os.environ, GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}')
    return launch_sim(
        request, 'gz sim',
        ['gz', 'sim', '-s', '-r', '-v', '3', str(WORLD)], env,
        ready=lambda e: 'x500' in gz(e, 'model', '--list')[1])


def rotor_speeds(env):
    """Return the joint velocity of each rotor, by its number, or None."""
    code, out, _ = gz(env, 'topic', '-e', '-t', '/x500/joint_states', '-n', '1',
                      timeout=30)
    if code != 0:
        return None
    speeds = {}
    for joint in out.split('joint {')[1:]:
        name = re.search(r'name: "rotor_(\d)_joint"', joint)
        # A field at zero is left out of the message's text.
        velocity = re.search(r'velocity: (\S+)', joint)
        if name:
            speeds[int(name.group(1))] = float(velocity.group(1)) if velocity else 0.0
    return speeds


def command(env, number, speed):
    """Publish one rotor's speed, as ArduPilotPlugin does for its channel."""
    code, _, err = gz(env, 'topic', '-t', f'/x500/rotor_{number}/cmd',
                      '-m', 'gz.msgs.Double', '-p', f'data: {speed}')
    assert code == 0, err


def command_until(env, number, speed, reached):
    """
    Command a rotor until `reached(speeds)` holds, publishing again each time.

    `gz topic` publishes once and leaves, and on a busy machine it can be
    gone before the bridge has found it: one message is not to be relied on.
    """
    def tried():
        command(env, number, speed)
        speeds = rotor_speeds(env)
        return bool(speeds) and reached(speeds)

    poll_until(tried, 40, lambda: f'rotor speeds: {rotor_speeds(env)}', interval=0.5)


def test_world_steps_as_arducopter_needs():
    """A 1 ms step, the IMU system, and the ArduPilot variant of the model."""
    world = ET.parse(WORLD).getroot().find('world')
    assert float(world.findtext('physics/max_step_size')) == 0.001
    assert 'gz-sim-imu-system' in [p.get('filename') for p in world.findall('plugin')]
    assert [i.findtext('uri') for i in world.findall('include')] == \
        ['model://x500_with_ardupilot']


def test_imu_reads_in_the_aircraft_axes(sim):
    """
    At rest the IMU ArduPilotPlugin reads has gravity on minus z.

    The plugin wants x forward, y right, z down. An accelerometer at rest
    reads the push of the ground, which is up: minus z in those axes. Read
    in the model's own axes it would be plus z, and the quad would flip.

    The quad is spawned above the ground and drops onto its gear. While it
    falls the accelerometer reads 0, and with ArduPilotPlugin loaded the
    world starts slowly enough for the first sample to come in the fall: the
    reading is taken once the quad rests.
    """
    readings = []

    def at_rest():
        code, out, _ = gz(sim, 'topic', '-e', '-t', IMU, '-n', '1', timeout=30)
        block = re.search(r'linear_acceleration \{([^}]*)\}', out) if code == 0 else None
        if block is None:
            return False
        # A field at zero is left out of the message's text.
        z = re.search(r'\bz: (\S+)', block.group(1))
        readings.append(float(z.group(1)) if z else 0.0)
        return readings[-1] == pytest.approx(-9.8, abs=0.2)

    poll_until(at_rest, 60, lambda: f'z read on {IMU}: {readings[-5:]}', interval=0.5)


@pytest.mark.parametrize('number', range(4))
def test_each_channel_turns_its_rotor(sim, number):
    """
    A speed on channel n's topic turns rotor n, and no other.

    Rotors 0 and 1 turn counter clockwise, 2 and 3 clockwise. Nothing but
    the bridge commands the motors here: no autopilot is running.
    """
    wanted = 300 / SLOWDOWN * (1 if number < 2 else -1)
    command_until(sim, number, 300,
                  lambda speeds: speeds[number] == pytest.approx(wanted, abs=0.5))
    speeds = rotor_speeds(sim)
    assert [n for n in speeds if n != number and abs(speeds[n]) > 0.5] == [], speeds
    command_until(sim, number, 0, lambda speeds: abs(speeds[number]) < 0.5)


def test_a_bad_number_stops_the_rotor_and_no_more(sim):
    """
    A value that is not a number is taken as 0, and the next number is obeyed.

    Passed on to the motor as it came, a NaN would stay in it: the rotor
    would stop there too, and then never answer a command again.
    """
    command_until(sim, 0, 200, lambda speeds: abs(speeds[0]) > 10)
    command_until(sim, 0, 'nan', lambda speeds: abs(speeds[0]) < 0.5)
    command_until(sim, 0, 200,
                  lambda speeds: speeds[0] == pytest.approx(200 / SLOWDOWN, abs=0.5))
    command_until(sim, 0, 0, lambda speeds: abs(speeds[0]) < 0.5)


def test_a_second_topic_for_an_actuator_is_reported_and_left_out(tmp_path):
    """
    An actuator takes one topic: the first is kept and the second is named.

    Both taken, they would write the same number, and the motor the second
    was meant for would stay at 0 without a word.
    """
    world = tmp_path / 'bridge_alone.sdf'
    world.write_text(BRIDGE_WORLD)
    env = dict(os.environ, GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}')
    code, out, err = gz(env, 'sim', '-s', '-r', '--iterations', '5', '-v', '3', str(world),
                        timeout=60)
    log = out + err
    assert code == 0, log
    assert log.count('actuator 0 has a <command_topic> already; '
                     '[/dupes/second] is left out') == 1, log
    assert '2 motors of [dupes]' in log, log


def test_ros_side_topics_are_still_there(sim):
    """The variant is additive: the default model's topics are all present."""
    needed = ('/x500/imu', '/x500/air_pressure', '/x500/mag', '/x500/gps/fix',
              '/x500/joint_states')
    listing = gz(sim, 'topic', '-l')[1].split()
    assert all(t in listing for t in needed), listing
