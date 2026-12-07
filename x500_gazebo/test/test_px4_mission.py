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
"""PX4 SITL: the packaged mission and how px4_mission.py reads plans."""

import importlib.util
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest

GZ_SHARE = Path(get_package_share_directory('x500_gazebo'))
PLAN = GZ_SHARE / 'missions' / 'x500_square.plan'
WORLD = GZ_SHARE / 'worlds' / 'x500_px4.sdf'

_SCRIPT = Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo' / 'px4_mission.py'
# The script imports mavlink_mission from beside itself.
sys.path.insert(0, str(_SCRIPT.parent))
_spec = importlib.util.spec_from_file_location('px4_mission', _SCRIPT)
px4_mission = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(px4_mission)


def world_origin():
    """Return the (lat, lon) the PX4 world puts its origin at."""
    coords = ET.parse(WORLD).getroot().find('world/spherical_coordinates')
    return float(coords.findtext('latitude_deg')), float(coords.findtext('longitude_deg'))


def ground_half_size():
    """Return half the side of the world's ground plane, in metres."""
    size = ET.parse(WORLD).getroot().find(
        "world/model[@name='ground_plane']/link/collision/geometry/plane/size")
    return min(float(v) for v in size.text.split()) / 2


def test_packaged_mission_starts_and_ends_on_the_ground():
    """A takeoff first, a landing last, waypoints between, and nothing else."""
    items = px4_mission.read_plan(PLAN)
    commands = [i['command'] for i in items]
    assert commands[0] == px4_mission.MAV_CMD_NAV_TAKEOFF
    assert commands[-1] == px4_mission.MAV_CMD_NAV_LAND
    assert set(commands[1:-1]) == {px4_mission.MAV_CMD_NAV_WAYPOINT}
    assert len(items) >= 4


def test_packaged_mission_stays_in_the_world():
    """
    Every item is over the world's ground plane, and flown well above it.

    The plan holds latitudes and longitudes; the world's origin says where
    they are. A plan made for another origin would send the quad off to it.
    """
    origin = world_origin()
    half = ground_half_size()
    items = px4_mission.read_plan(PLAN)
    for number, item in enumerate(items, 1):
        north, east = px4_mission.metres_from(origin, item['lat'], item['lon'])
        assert abs(north) < half - 10 and abs(east) < half - 10, \
            f'item {number} is {north:.0f} m north, {east:.0f} m east of the origin'
        assert item['frame'] == px4_mission.MAV_FRAME_GLOBAL_RELATIVE_ALT
        if item['command'] != px4_mission.MAV_CMD_NAV_LAND:
            assert 2.0 <= item['alt'] <= 30.0, f'item {number} is flown at {item["alt"]} m'
    # It takes off from and lands at the origin, where the world has the quad.
    for item in (items[0], items[-1]):
        north, east = px4_mission.metres_from(origin, item['lat'], item['lon'])
        assert math.hypot(north, east) < 0.5
    # And it goes somewhere: the square has a side of 10 m.
    far = max(math.hypot(*px4_mission.metres_from(origin, i['lat'], i['lon'])) for i in items)
    assert far == pytest.approx(math.hypot(10, 10), abs=0.1)


def test_unused_parameters_are_nan():
    """
    A parameter a command does not use is NaN, never a number.

    PX4 (since v1.18) checks them and refuses the item otherwise, with only
    "IGN MISSION_ITEM: Invalid item" to say so. A waypoint uses its hold time,
    acceptance radius and pass radius; a takeoff and a landing use none of
    the first three; yaw is left to PX4 everywhere.
    """
    for item in px4_mission.read_plan(PLAN):
        used = 3 if item['command'] == px4_mission.MAV_CMD_NAV_WAYPOINT else 0
        assert not any(math.isnan(v) for v in item['params'][:used])
        assert all(math.isnan(v) for v in item['params'][used:])


def test_plan_is_what_qgroundcontrol_writes():
    """The file has the envelope of a QGroundControl plan, for PX4, a multicopter."""
    plan = json.loads(PLAN.read_text())
    assert plan['fileType'] == 'Plan' and plan['version'] == 1
    assert plan['mission']['firmwareType'] == 12      # MAV_AUTOPILOT_PX4
    assert plan['mission']['vehicleType'] == 2        # MAV_TYPE_QUADROTOR
    origin = world_origin()
    home = plan['mission']['plannedHomePosition']
    assert math.hypot(*px4_mission.metres_from(origin, home[0], home[1])) < 0.5
    assert [i['doJumpId'] for i in plan['mission']['items']] == \
        list(range(1, len(plan['mission']['items']) + 1))


def test_metres_from():
    """A hundredth of a degree north is 1113 m; east, less by the cosine."""
    north, east = px4_mission.metres_from((45.0, 10.0), 45.01, 10.0)
    assert north == pytest.approx(1113.2, abs=0.1) and east == pytest.approx(0.0)
    north, east = px4_mission.metres_from((45.0, 10.0), 45.0, 10.01)
    assert north == pytest.approx(0.0)
    assert east == pytest.approx(1113.2 * math.cos(math.radians(45.0)), abs=0.1)


def test_plans_that_cannot_be_flown_are_refused(tmp_path):
    """A plan that is not one, or has what this does not send, exits with the reason."""
    def refusal(text):
        path = tmp_path / 'p.plan'
        path.write_text(text)
        with pytest.raises(SystemExit) as stop:
            px4_mission.read_plan(path)
        return str(stop.value)

    assert 'cannot read a mission' in refusal('not json')
    assert 'cannot read a mission' in refusal('{"mission": {}}')
    assert 'is empty' in refusal('{"mission": {"items": []}}')
    assert 'only simple items' in refusal(
        '{"mission": {"items": [{"type": "ComplexItem"}]}}')
    assert 'needs 7 params' in refusal(
        '{"mission": {"items": [{"type": "SimpleItem", "command": 16, "params": [0, 0]}]}}')
    assert 'no position' in refusal(
        '{"mission": {"items": [{"type": "SimpleItem", "command": 16, '
        '"params": [0, 0, 0, null, null, null, 5]}]}}')
    assert 'autoContinue false' in refusal(
        '{"mission": {"items": [{"type": "SimpleItem", "command": 16, '
        '"autoContinue": false, "params": [0, 0, 0, null, 47.0, 8.0, 5]}]}}')
    with pytest.raises(SystemExit) as stop:
        px4_mission.read_plan(tmp_path / 'missing.plan')
    assert 'cannot read a mission' in str(stop.value)


def test_an_item_px4_asks_for_past_the_end_is_refused():
    """PX4 asks for items by number; one the mission does not have is said, not raised."""
    items = px4_mission.read_plan(PLAN)
    assert px4_mission.item_asked_for(items, 0) is items[0]
    assert px4_mission.item_asked_for(items, len(items) - 1) is items[-1]
    for seq in (len(items), len(items) + 3, -1):
        with pytest.raises(SystemExit) as stop:
            px4_mission.item_asked_for(items, seq)
        assert f'of a mission of {len(items)}' in str(stop.value)


class Sender:
    """A MAVLink message, or a link's target, as far as who it is goes."""

    def __init__(self, system, component):
        self.target_system, self.target_component = system, component

    def get_srcSystem(self):  # noqa: N802 pymavlink's name
        return self.target_system

    def get_srcComponent(self):  # noqa: N802 pymavlink's name
        return self.target_component


def test_only_the_autopilot_says_the_vehicle_disarmed():
    """A heartbeat of another component of the vehicle's system is not the autopilot's."""
    link = Sender(1, 1)
    assert px4_mission.from_autopilot(Sender(1, 1), link)
    assert not px4_mission.from_autopilot(Sender(1, 100), link), 'a camera'
    assert not px4_mission.from_autopilot(Sender(1, 154), link), 'a gimbal'
    assert not px4_mission.from_autopilot(Sender(2, 1), link), 'another vehicle'
