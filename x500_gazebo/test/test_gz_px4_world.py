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
Headless Gazebo: the PX4 world gives PX4 what it subscribes to.

No PX4 runs here. These are the topics its Gazebo bridge reads and the one
it writes, by the names fixed in its code (PX4 v1.18.0, GZBridge.cpp and
GZMixingInterfaceESC.cpp), for the world and model this package ships.
"""

import os
from pathlib import Path
import uuid

from ament_index_python.packages import get_package_share_directory
from conftest import launch_sim, make_cli, poll_until
import pytest

WORLD = Path(get_package_share_directory('x500_gazebo')) / 'worlds' / 'x500_px4.sdf'
SENSORS = '/world/x500_px4/model/x500/link/base_link/sensor'
# topic under SENSORS, and a field its message must carry
PX4_TOPICS = {
    'imu_sensor/imu': 'linear_acceleration',
    'air_pressure_sensor/air_pressure': 'pressure',
    'magnetometer_sensor/magnetometer': 'field_tesla',
    'navsat_sensor/navsat': 'latitude_deg',
}

gz = make_cli('gz')


@pytest.fixture(scope='module')
def sim(request):
    """Start a headless gz server on an isolated partition; yield its env."""
    env = dict(os.environ, GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}')
    return launch_sim(
        request, 'gz sim',
        ['gz', 'sim', '-s', '-r', '-v', '3', str(WORLD)], env,
        ready=lambda e: 'x500' in gz(e, 'model', '--list')[1])


def test_world_has_the_topics_px4_reads(sim):
    """The four sensor topics, the clock and the poses are advertised."""
    needed = [f'{SENSORS}/{t}' for t in PX4_TOPICS] + [
        '/world/x500_px4/clock', '/world/x500_px4/pose/info']
    poll_until(
        lambda: all(t in gz(sim, 'topic', '-l')[1].split() for t in needed), 30,
        lambda: f'missing topics; last listing:\n{gz(sim, "topic", "-l")[1]}')


@pytest.mark.parametrize('topic', sorted(PX4_TOPICS))
def test_px4_sensor_publishes(sim, topic):
    """Each sensor PX4 reads streams data on PX4's topic."""
    code, out, err = gz(sim, 'topic', '-e', '-t', f'{SENSORS}/{topic}', '-n', '1',
                        timeout=30)
    assert code == 0 and PX4_TOPICS[topic] in out, f'no data on {topic}\n{err}'


def test_imu_is_not_frozen(sim):
    """
    Two IMU samples of the quad at rest differ.

    PX4 declares a sensor that repeats itself stale and will not arm; the
    noise on the PX4 sensors is what keeps a parked vehicle alive to it.
    """
    samples = set()
    for _ in range(4):
        code, out, _ = gz(sim, 'topic', '-e', '-t', f'{SENSORS}/imu_sensor/imu',
                          '-n', '1', timeout=30)
        assert code == 0
        samples.add(out.split('angular_velocity')[1])
    assert len(samples) > 1, 'the IMU repeats the same sample'


def test_motors_listen_where_px4_commands(sim):
    """The four motors subscribe to /x500/command/motor_speed, as Actuators."""
    code, out, err = gz(sim, 'topic', '-i', '-t', '/x500/command/motor_speed')
    assert code == 0, err
    subscribers = out.split('Subscribers')[1] if 'Subscribers' in out else ''
    assert subscribers.count('gz.msgs.Actuators') == 4, out


def test_ros_side_topics_are_still_there(sim):
    """The variant is additive: the default model's topics are all present."""
    needed = ('/x500/imu', '/x500/air_pressure', '/x500/mag', '/x500/gps/fix',
              '/x500/joint_states')
    listing = gz(sim, 'topic', '-l')[1].split()
    assert all(t in listing for t in needed), listing
