#!/usr/bin/env python3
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
Upload a mission to a PX4 SITL vehicle over MAVLink and fly it.

What a ground station does when you press Upload and then Start, without
one: for flying a mission from a script, or checking one with no display.

    ros2 run x500_gazebo px4_mission.py                       # the packaged square
    ros2 run x500_gazebo px4_mission.py my.plan --instance 1

The mission is a QGroundControl .plan file. It is uploaded, PX4 is put in
its mission mode and armed, and the flight is followed until the vehicle
lands and disarms; the exit code says whether it did. Needs pymavlink,
which PX4's Python environment has (docs getting-started/px4-setup).
"""

import argparse
import json
import math
import pathlib
import sys
import time

from ament_index_python.packages import get_package_share_directory

# MAVLink numbers used here (common.xml); named so the code reads.
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
# PX4's custom mode for AUTO.MISSION: main mode 4, sub mode 4.
PX4_MAIN_AUTO = 4
PX4_SUB_MISSION = 4
# PX4's "onboard" MAVLink link of instance n sends to this port plus n.
ONBOARD_PORT = 14540
EARTH_RADIUS = 6378137.0


def read_plan(path):
    """
    Return the items of a QGroundControl plan as dicts ready to send.

    Each has command, frame, params (four numbers, NaN where the plan has
    null: PX4 refuses an item whose unused parameters are not NaN), lat and
    lon in degrees and alt in metres. Only simple items are understood, and
    only ones the vehicle goes on from by itself (autoContinue).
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
        # Every item is sent to PX4 as one it goes on from; a plan that stops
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


def connect(instance, timeout):
    """Return a MAVLink connection to a PX4 instance, after its autopilot's heartbeat."""
    try:
        from pymavlink import mavutil
    except ImportError:
        sys.exit('pymavlink is not installed: source the PX4 environment '
                 '(docs getting-started/px4-setup) or `pip install pymavlink`')
    link = mavutil.mavlink_connection(f'udpin:127.0.0.1:{ONBOARD_PORT + instance}')
    deadline = time.time() + timeout
    while time.time() < deadline:
        beat = link.wait_heartbeat(timeout=max(0.1, deadline - time.time()))
        # Whoever else is heard on the port is not who to talk to.
        if beat is not None and beat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            link.target_system = beat.get_srcSystem()
            link.target_component = beat.get_srcComponent()
            return link, mavutil.mavlink
    sys.exit(f'no PX4 heard on UDP port {ONBOARD_PORT + instance} in {timeout:.0f} s: '
             'is px4_sitl.py running with this --instance?')


def item_asked_for(items, seq):
    """Return the item PX4 asks for by its number, from 0; exit if there is none."""
    if not 0 <= seq < len(items):
        sys.exit(f'PX4 asked for item {seq + 1} of a mission of {len(items)}: '
                 'an earlier upload may have been left half done; start PX4 again')
    return items[seq]


def upload(link, mav, items, timeout):
    """Send the items when PX4 asks for each; exit on a refusal."""
    link.mav.mission_count_send(link.target_system, link.target_component, len(items), 0)
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = link.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                              blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.get_type() == 'MISSION_ACK':
            if msg.type != mav.MAV_MISSION_ACCEPTED:
                name = mav.enums['MAV_MISSION_RESULT'][msg.type].name
                sys.exit(f'PX4 refused the mission: {name}')
            # Back to the first item. PX4 keeps a mission and how far it got
            # across restarts, and takes the same one uploaded again for the
            # one it already finished: armed, it reports "Mission finished"
            # and never leaves the ground. MAVLink has a command in place of
            # this message, MAV_CMD_DO_SET_MISSION_CURRENT; PX4 v1.18.0 does
            # not take it, so the message it is.
            link.mav.mission_set_current_send(link.target_system, link.target_component, 0)
            return
        item = item_asked_for(items, msg.seq)
        common = (link.target_system, link.target_component, msg.seq, item['frame'],
                  item['command'], 0, 1, *item['params'])
        if msg.get_type() == 'MISSION_REQUEST_INT':
            link.mav.mission_item_int_send(
                *common, int(round(item['lat'] * 1e7)), int(round(item['lon'] * 1e7)),
                item['alt'], 0)
        else:
            link.mav.mission_item_send(*common, item['lat'], item['lon'], item['alt'], 0)
    sys.exit('PX4 did not finish taking the mission')


def command(link, mav, number, *params):
    """Send a command and return whether PX4 accepted it."""
    padded = list(params) + [0] * (7 - len(params))
    link.mav.command_long_send(link.target_system, link.target_component, number, 0, *padded)
    deadline = time.time() + 5
    while time.time() < deadline:
        ack = link.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if ack is not None and ack.command == number:
            return ack.result == mav.MAV_RESULT_ACCEPTED
    return False


def fly(link, mav, count, timeout):
    """
    Start the mission and follow it to the ground.

    Returns the track's summary: items reached, farthest and highest points,
    and whether the vehicle disarmed after having flown.
    """
    def heartbeat():
        # PX4 wants to hear a ground station, as it would from QGroundControl.
        link.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    heartbeat()
    if not command(link, mav, mav.MAV_CMD_DO_SET_MODE,
                   mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_MAIN_AUTO, PX4_SUB_MISSION):
        sys.exit('PX4 did not take the mission mode')
    # Arming is refused for the first seconds, while the estimator settles.
    armed = False
    for _ in range(15):
        heartbeat()
        if command(link, mav, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            armed = True
            break
        time.sleep(1)
    if not armed:
        sys.exit('PX4 refused to arm: ask it why with `commander check`')
    print('armed, mission started')

    reached, far, high, flown, landed, grounded = set(), 0.0, 0.0, False, False, None
    start = last_beat = last_print = time.time()
    while time.time() - start < timeout:
        if time.time() - last_beat > 1:
            heartbeat()
            last_beat = time.time()
        msg = link.recv_match(type=['LOCAL_POSITION_NED', 'MISSION_ITEM_REACHED', 'HEARTBEAT'],
                              blocking=True, timeout=1)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == 'MISSION_ITEM_REACHED':
            if msg.seq not in reached:
                print(f'  reached item {msg.seq + 1} of {count}')
            reached.add(msg.seq)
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
            # Disarmed again without having left the ground: PX4 gives a
            # vehicle that does not take off about ten seconds.
            grounded = grounded or time.time()
            if time.time() - grounded > 3:
                print('PX4 disarmed without taking off')
                break
    return {'reached': len(reached), 'far': far, 'high': high, 'landed': landed}


def main(argv=None):
    share = pathlib.Path(get_package_share_directory('x500_gazebo'))
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('plan', nargs='?', default=str(share / 'missions' / 'x500_square.plan'),
                    help='a QGroundControl .plan file (default: the packaged square)')
    ap.add_argument('--instance', type=int, default=0,
                    help='the PX4 instance to talk to (default: 0)')
    ap.add_argument('--timeout', type=float, default=300.0,
                    help='seconds to let the flight take (default: 300)')
    ap.add_argument('--upload-only', action='store_true',
                    help='upload the mission and stop, without flying it')
    args = ap.parse_args(argv)

    items = read_plan(args.plan)
    link, mav = connect(args.instance, 30)
    upload(link, mav, items, 30)
    print(f'uploaded {len(items)} items from {args.plan}')
    if args.upload_only:
        return 0
    result = fly(link, mav, len(items), args.timeout)
    print(f'reached {result["reached"]} of {len(items)} items; farthest '
          f'{result["far"]:.1f} m from the start, highest {result["high"]:.1f} m; '
          + ('landed and disarmed' if result['landed'] else 'DID NOT LAND in time'))
    return 0 if result['landed'] and result['reached'] == len(items) else 1


if __name__ == '__main__':
    sys.exit(main())
