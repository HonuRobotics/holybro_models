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
The launch with ardupilot:=true: the ArduPilot variant, in a 1 ms world.

No ArduPilot runs here, and its Gazebo plugin need not be installed. What is
checked is what the launch does with the option: which world it takes, which
model it spawns, and that the ROS side is as without it.
"""

import functools
import os
from pathlib import Path
import signal
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from conftest import launch_sim, make_cli, poll_until, stop_process_group
import pytest

WORLDS = Path(get_package_share_directory('x500_gazebo')) / 'worlds'
LAUNCH = ['ros2', 'launch', 'x500_gazebo', 'sim.launch.xml', 'gui:=false',
          'ardupilot:=true', 'ardupilot_instance:=1']

ros = make_cli('ros2', default_timeout=15)
gz = make_cli('gz')


@pytest.fixture(scope='module')
def sim(request):
    """Bring up sim.launch.xml headless with the option; yield the env."""
    env = dict(os.environ,
               GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}',
               ROS_DOMAIN_ID=str(int(uuid.uuid4().hex[:2], 16) % 100 + 1))
    # SIGINT first so ros2 launch shuts its children down in order.
    return launch_sim(
        request, 'ros2 launch', LAUNCH, env,
        ready=lambda e: '/robot_state_publisher' in ros(e, 'node', 'list')[1],
        stop=functools.partial(stop_process_group,
                               sig=signal.SIGINT, grace=20))


def world_without_its_name_and_step(name):
    """Return a world file's content with its name and step size blanked."""
    world = ET.parse(WORLDS / name).getroot().find('world')
    world.set('name', '')
    physics = world.find('physics')
    physics.set('name', '')
    physics.find('max_step_size').text = ''
    return ET.canonicalize(ET.tostring(world), strip_text=True)


def test_the_1ms_ground_is_the_ground_but_for_its_step():
    """x500_ground_1ms.sdf is x500_ground.sdf at a 1 ms step, and has no vehicle."""
    world = ET.parse(WORLDS / 'x500_ground_1ms.sdf').getroot().find('world')
    assert world.get('name') == 'x500_ground_1ms'
    assert float(world.findtext('physics/max_step_size')) == 0.001
    assert world.find('include') is None
    assert world_without_its_name_and_step('x500_ground_1ms.sdf') == \
        world_without_its_name_and_step('x500_ground.sdf')


def test_launch_takes_the_1ms_world(sim):
    """With the option and no world given, the launch runs the 1 ms ground."""
    poll_until(
        lambda: '/world/x500_ground_1ms/stats' in gz(sim, 'topic', '-l')[1].split(), 30,
        lambda: f'last listing:\n{gz(sim, "topic", "-l")[1]}')


def test_launch_spawns_the_ardupilot_variant(sim):
    """The quad is the variant: its channels' topics are there, one per rotor."""
    needed = [f'/x500/rotor_{n}/cmd' for n in range(4)]
    poll_until(
        lambda: all(t in gz(sim, 'topic', '-l')[1].split() for t in needed), 60,
        lambda: f'missing topics; last listing:\n{gz(sim, "topic", "-l")[1]}')


def test_the_option_given_as_1_takes_the_world_and_the_variant(request):
    """
    ardupilot:=1 is ardupilot:=true: the 1 ms world and the variant together.

    One without the other is a quad ArduCopter cannot arm, or a world that
    steps four times as often for nothing.
    """
    env = dict(os.environ,
               GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}',
               ROS_DOMAIN_ID=str(int(uuid.uuid4().hex[:2], 16) % 100 + 1))
    launch_sim(
        request, 'ros2 launch',
        ['ros2', 'launch', 'x500_gazebo', 'sim.launch.xml', 'gui:=false', 'ardupilot:=1'],
        env, ready=lambda e: '/robot_state_publisher' in ros(e, 'node', 'list')[1],
        stop=functools.partial(stop_process_group, sig=signal.SIGINT, grace=20))
    needed = ['/world/x500_ground_1ms/stats'] + [f'/x500/rotor_{n}/cmd' for n in range(4)]
    poll_until(
        lambda: all(t in gz(env, 'topic', '-l')[1].split() for t in needed), 60,
        lambda: f'missing topics; last listing:\n{gz(env, "topic", "-l")[1]}')


def test_ros_side_is_as_without_the_option(sim):
    """The bridge and the state publisher run, and the flight sensors are bridged."""
    needed = ('/ros_gz_container', '/robot_state_publisher', '/ros_gz_bridge')
    poll_until(
        lambda: all(n in ros(sim, 'node', 'list')[1] for n in needed), 30,
        lambda: f'missing nodes; last listing:\n{ros(sim, "node", "list")[1]}')
    topics = ros(sim, 'topic', 'list')[1].split()
    assert all(t in topics for t in ('/x500/imu', '/x500/mag', '/x500/joint_states')), topics
