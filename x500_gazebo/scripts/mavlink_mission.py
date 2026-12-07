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
Read a QGroundControl plan, upload it over MAVLink and follow the flight.

Not a tool: px4_mission.py and ardupilot_mission.py import it from beside
them. The mission protocol is MAVLink's and the same for both; what is one
autopilot's (how it is reached, how a mission is started, what it wants in
an item's unused parameters) stays in its own script.
"""

import json
import math
import pathlib
import sys
import time

# MAVLink numbers used here (common.xml); named so the code reads.
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
EARTH_RADIUS = 6378137.0


def read_plan(path):
    """
    Return the items of a QGroundControl plan as dicts ready to send.

    Each has command, frame, params (four numbers, NaN where the plan has
    null: PX4 refuses an unused parameter that is not NaN, and ArduPilot
    one that is, so each script sends its own), lat and lon in degrees and
    alt in metres. Only simple items are understood, and only ones the
    vehicle goes on from by itself (autoContinue).
    """
    try:
        plan = json.loads(pathlib.Path(path).read_text())
        raw = plan['mission']['items']
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit(f'cannot read a mission from {str(path)!r}: {error}')
    items = []
    for number, entry in enumerate(raw, 1):
        if entry.get('type') != 'SimpleItem':
            sys.exit(f'{path}: item {number} is a {entry.get("type")!r}; '
                     'only simple items are supported')
        params = entry.get('params') or []
        if len(params) != 7:
            sys.exit(f'{path}: item {number} needs 7 params, has {len(params)}')
        numbers = [math.nan if p is None else float(p) for p in params]
        if any(math.isnan(v) for v in numbers[4:]):
            sys.exit(f'{path}: item {number} has no position')
        # Every item is sent as one the vehicle goes on from; a plan that stops
        # at one would be flown straight through, so it is not flown at all.
        if not entry.get('autoContinue', True):
            sys.exit(f'{path}: item {number} has autoContinue false; a mission '
                     'with a stop in it is not supported')
        items.append({'command': int(entry['command']),
                      'frame': int(entry.get('frame', MAV_FRAME_GLOBAL_RELATIVE_ALT)),
                      'params': numbers[:4], 'lat': numbers[4], 'lon': numbers[5],
                      'alt': numbers[6]})
    if not items:
        sys.exit(f'{path}: the mission is empty')
    return items


def metres_from(origin, lat, lon):
    """Return how far north and east of an origin (lat, lon) a point is, in metres."""
    north = math.radians(lat - origin[0]) * EARTH_RADIUS
    east = (math.radians(lon - origin[1]) * EARTH_RADIUS
            * math.cos(math.radians(origin[0])))
    return north, east


def from_autopilot(msg, link):
    """
    Return whether a message comes from the autopilot the link talks to.

    Its system is not enough: a camera, a gimbal or a forwarded link on the
    same system send heartbeats too, never armed, and one of those must not
    be taken for the vehicle having disarmed.
    """
    return (msg.get_srcSystem(), msg.get_srcComponent()) == \
        (link.target_system, link.target_component)


class Refused(SystemExit):
    """An autopilot refused a mission; `reason` is MAVLink's name for why."""

    def __init__(self, who, reason):
        super().__init__(f'{who} refused the mission: {reason}')
        self.reason = reason


def pymavlink(hint):
    """Return pymavlink's mavutil, or exit saying where it comes from."""
    try:
        from pymavlink import mavutil
    except ImportError:
        sys.exit(f'pymavlink is not installed: {hint} or `pip install pymavlink`')
    return mavutil


def wait_for_autopilot(link, mavutil, timeout):
    """Wait for an autopilot's heartbeat on a link and aim the link at it; False if none."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        beat = link.wait_heartbeat(timeout=max(0.1, deadline - time.time()))
        # Whoever else is heard on the link is not who to talk to.
        if beat is not None and beat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            link.target_system = beat.get_srcSystem()
            link.target_component = beat.get_srcComponent()
            return True
    return False


def item_asked_for(items, seq, who='PX4'):
    """Return the item the autopilot asks for by its number, from 0; exit if there is none."""
    if not 0 <= seq < len(items):
        sys.exit(f'{who} asked for item {seq + 1} of a mission of {len(items)}: '
                 f'an earlier upload may have been left half done; start {who} again')
    return items[seq]


def upload(link, mav, items, timeout, who='PX4'):
    """Send the items when the autopilot asks for each; exit, with Refused, on a refusal."""
    link.mav.mission_count_send(link.target_system, link.target_component, len(items), 0)
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = link.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                              blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.get_type() == 'MISSION_ACK':
            if msg.type != mav.MAV_MISSION_ACCEPTED:
                raise Refused(who, mav.enums['MAV_MISSION_RESULT'][msg.type].name)
            return
        item = item_asked_for(items, msg.seq, who)
        common = (link.target_system, link.target_component, msg.seq, item['frame'],
                  item['command'], 0, 1, *item['params'])
        if msg.get_type() == 'MISSION_REQUEST_INT':
            link.mav.mission_item_int_send(
                *common, int(round(item['lat'] * 1e7)), int(round(item['lon'] * 1e7)),
                item['alt'], 0)
        else:
            link.mav.mission_item_send(*common, item['lat'], item['lon'], item['alt'], 0)
    sys.exit(f'{who} did not finish taking the mission')


def command(link, mav, number, *params):
    """Send a command and return whether the autopilot accepted it."""
    padded = list(params) + [0] * (7 - len(params))
    link.mav.command_long_send(link.target_system, link.target_component, number, 0, *padded)
    deadline = time.time() + 5
    while time.time() < deadline:
        ack = link.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if ack is not None and ack.command == number:
            return ack.result == mav.MAV_RESULT_ACCEPTED
    return False


def follow(link, mav, count, timeout, who='PX4', heartbeat=None, first=0):
    """
    Follow a mission that was started, to the ground.

    Returns the track's summary: items reached, farthest and highest points,
    and whether the vehicle disarmed after having flown. `heartbeat`, if
    given, is called about once a second, for an autopilot that wants to
    hear a ground station. `first` is the number the autopilot gives the
    first of the `count` items.
    """
    reached, far, high, flown, landed, grounded = set(), 0.0, 0.0, False, False, None
    start = last_beat = last_print = time.time()
    while time.time() - start < timeout:
        if heartbeat and time.time() - last_beat > 1:
            heartbeat()
            last_beat = time.time()
        msg = link.recv_match(type=['LOCAL_POSITION_NED', 'MISSION_ITEM_REACHED', 'HEARTBEAT'],
                              blocking=True, timeout=1)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == 'MISSION_ITEM_REACHED':
            number = msg.seq - first
            if 0 <= number < count and number not in reached:
                print(f'  reached item {number + 1} of {count}')
                reached.add(number)
        elif kind == 'LOCAL_POSITION_NED':
            far = max(far, math.hypot(msg.x, msg.y))
            high = max(high, -msg.z)
            flown = flown or -msg.z > 1.0
            if time.time() - last_print > 5:
                last_print = time.time()
                print(f'  {time.time() - start:4.0f} s  north {msg.x:6.1f}  east {msg.y:6.1f}'
                      f'  up {-msg.z:5.1f}')
        elif from_autopilot(msg, link) and \
                not msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
            if flown:
                landed = True
                break
            # Disarmed again without having left the ground: an autopilot
            # gives a vehicle that does not take off about ten seconds.
            grounded = grounded or time.time()
            if time.time() - grounded > 3:
                print(f'{who} disarmed without taking off')
                break
    return {'reached': len(reached), 'far': far, 'high': high, 'landed': landed}


def report(result, count):
    """Print a flight's summary; return 0 if every item was reached and it landed, else 1."""
    print(f'reached {result["reached"]} of {count} items; farthest '
          f'{result["far"]:.1f} m from the start, highest {result["high"]:.1f} m; '
          + ('landed and disarmed' if result['landed'] else 'DID NOT LAND in time'))
    return 0 if result['landed'] and result['reached'] == count else 1
