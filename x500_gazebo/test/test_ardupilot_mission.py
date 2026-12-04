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
"""ArduPilot SITL: the packaged mission as ardupilot_mission.py sends it."""

import importlib.util
import math
from pathlib import Path
import sys

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest

PLAN = Path(get_package_share_directory('x500_gazebo')) / 'missions' / 'x500_square.plan'
_LIB = Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo'
# The scripts import mavlink_mission from beside themselves.
sys.path.insert(0, str(_LIB))


def load(name):
    """Return one of the package's scripts as a module."""
    spec = importlib.util.spec_from_file_location(name, _LIB / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ardupilot_mission = load('ardupilot_mission')
px4_mission = load('px4_mission')
mavlink_mission = load('mavlink_mission')


def test_both_autopilots_read_the_same_plan():
    """One file and one reader: what PX4 is sent is what ArduPilot starts from."""
    assert ardupilot_mission.read_plan is not None
    assert ardupilot_mission.read_plan.__code__ is px4_mission.read_plan.__code__
    assert ardupilot_mission.read_plan(PLAN)[0]['command'] == \
        mavlink_mission.MAV_CMD_NAV_TAKEOFF


def test_plan_goes_after_ardupilots_home():
    """The plan follows the first place, which ArduPilot overwrites with its home."""
    items = ardupilot_mission.read_plan(PLAN)
    sent = ardupilot_mission.for_ardupilot(items)
    assert len(sent) == len(items) + 1
    for ours, theirs in zip(items, sent[1:]):
        assert (ours['command'], ours['frame'], ours['lat'], ours['lon'], ours['alt']) == \
            (theirs['command'], theirs['frame'], theirs['lat'], theirs['lon'], theirs['alt'])
    assert sent[0]['command'] == mavlink_mission.MAV_CMD_NAV_WAYPOINT


def test_unused_parameters_are_zero_for_ardupilot():
    """
    Where the plan has nothing, ArduPilot is sent 0, and the plan is left as it was.

    PX4 wants NaN there and ArduPilot refuses it, so the reader keeps the
    NaN and each script sends its own.
    """
    items = ardupilot_mission.read_plan(PLAN)
    assert any(math.isnan(p) for item in items for p in item['params'])
    for item in ardupilot_mission.for_ardupilot(items):
        assert len(item['params']) == 4
        assert not any(math.isnan(p) for p in item['params'])
    # A parameter that is used keeps its number: a waypoint's radius.
    waypoint = [i for i in items if i['command'] == mavlink_mission.MAV_CMD_NAV_WAYPOINT][0]
    sent = ardupilot_mission.for_ardupilot([waypoint])[1]
    assert sent['params'][:3] == waypoint['params'][:3]
    assert any(math.isnan(p) for item in items for p in item['params']), \
        'the plan read was changed'


def test_a_refusal_says_why_and_is_an_exit():
    """A refused mission ends the script with a message, and names MAVLink's reason."""
    refusal = mavlink_mission.Refused('ArduPilot', 'MAV_MISSION_NO_SPACE')
    assert isinstance(refusal, SystemExit)
    assert refusal.reason == 'MAV_MISSION_NO_SPACE'
    assert 'ArduPilot refused the mission: MAV_MISSION_NO_SPACE' in str(refusal.code)
    with pytest.raises(SystemExit):
        raise refusal


def test_ports_are_sitls():
    """They are the first two serial ports of SITL, which move by 10 for each instance."""
    assert ardupilot_mission.SERIAL0_PORT == 5760
    assert ardupilot_mission.SERIAL1_PORT == 5762
