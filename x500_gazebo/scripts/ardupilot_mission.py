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
Upload a mission to an ArduCopter SITL vehicle over MAVLink and fly it.

What a ground station does when you press Upload and then Start, without
one: for flying a mission from a script, or checking one with no display.

    ros2 run x500_gazebo ardupilot_mission.py                   # the packaged square
    ros2 run x500_gazebo ardupilot_mission.py my.plan --instance 1

The mission is a QGroundControl .plan file, the same one px4_mission.py
flies under PX4. It is uploaded, the vehicle is armed and put in AUTO, and
the flight is followed until the vehicle lands and disarms; the exit code
says whether it did. Needs pymavlink, which ArduPilot's Python environment
has (gz-maritime docs, tutorials/autopilot/ardupilot-setup).
"""

import argparse
import math
import pathlib
import sys
import time

from ament_index_python.packages import get_package_share_directory
from mavlink_mission import (command, follow, MAV_CMD_NAV_LAND, MAV_CMD_NAV_WAYPOINT,
                             MAV_FRAME_GLOBAL_RELATIVE_ALT, pymavlink, read_plan,
                             Refused, report, upload, wait_for_autopilot)

# ArduCopter's flight modes, by their numbers (its custom mode).
GUIDED = 4
AUTO = 3
# MAVLink's number for the message with the position the flight is followed by.
LOCAL_POSITION_NED = 32
# SITL's serial ports, of instance n, listen on these TCP ports plus 10 n.
# MAVProxy, when it is running, holds the first, and SITL then opens the
# second for one more ground station. With no MAVProxy the first is free,
# and SITL waits for somebody on it before it does anything else.
SERIAL0_PORT = 5760
SERIAL1_PORT = 5762


def for_ardupilot(items):
    """
    Return a plan's items as ArduPilot takes them.

    Two things differ from the plan. ArduPilot keeps its home in the first
    place of a mission, and overwrites whatever is sent there, so the plan's
    items go after one in its place. And where the plan leaves a parameter
    unused, ArduPilot wants 0, and refuses the NaN that PX4 wants.
    """
    sent = [{**item, 'params': [0.0 if math.isnan(p) else p for p in item['params']]}
            for item in items]
    home = {'command': MAV_CMD_NAV_WAYPOINT, 'frame': MAV_FRAME_GLOBAL_RELATIVE_ALT,
            'params': [0.0] * 4, 'lat': sent[0]['lat'], 'lon': sent[0]['lon'], 'alt': 0.0}
    return [home] + sent


def connect(instance, timeout):
    """Return a MAVLink connection to an ArduCopter instance, after its heartbeat."""
    mavutil = pymavlink(
        'source the ArduPilot environment (gz-maritime docs, tutorials/autopilot/ardupilot-setup)')
    ports = [port + 10 * instance for port in (SERIAL1_PORT, SERIAL0_PORT)]
    deadline = time.time() + timeout
    while time.time() < deadline:
        for port in ports:
            try:
                link = mavutil.mavlink_connection(f'tcp:127.0.0.1:{port}', retries=0)
            except OSError:
                continue
            if wait_for_autopilot(link, mavutil, max(1.0, deadline - time.time())):
                return link, mavutil.mavlink
            link.close()
        time.sleep(1)
    sys.exit(f'no ArduPilot heard on TCP port {ports[0]} or {ports[1]} in {timeout:.0f} s: '
             'is ardupilot_sitl.py running with this --instance?')


def upload_when_ready(link, mav, items, timeout):
    """
    Upload the items, waiting for an ArduPilot that has just started.

    For its first seconds ArduPilot has no room for a mission and says so
    (MAV_MISSION_NO_SPACE); any other refusal is final.
    """
    deadline = time.time() + timeout
    while True:
        try:
            return upload(link, mav, items, timeout, 'ArduPilot')
        except Refused as refusal:
            if refusal.reason != 'MAV_MISSION_NO_SPACE' or time.time() > deadline:
                raise
            time.sleep(2)


def set_mode(link, mav, mode):
    """Put ArduCopter in a flight mode; return whether it took it."""
    return command(link, mav, mav.MAV_CMD_DO_SET_MODE,
                   mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)


def fly(link, mav, count, timeout):
    """
    Start the mission and follow it to the ground.

    Returns the track's summary: items reached, farthest and highest points,
    and whether the vehicle disarmed after having flown.
    """
    # ArduPilot sends the position only if asked: five times a second.
    command(link, mav, mav.MAV_CMD_SET_MESSAGE_INTERVAL, LOCAL_POSITION_NED, 200000)
    # ArduCopter arms in GUIDED with nobody at the sticks, and not in AUTO.
    if not set_mode(link, mav, GUIDED):
        sys.exit('ArduPilot did not take the GUIDED mode')
    # Arming is refused until its position estimate is ready, half a minute
    # after it starts.
    armed = False
    for _ in range(60):
        if command(link, mav, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            armed = True
            break
        time.sleep(1)
    if not armed:
        sys.exit('ArduPilot refused to arm: its console says why (PreArm: ...)')
    # AUTO, and the word to begin: with no throttle stick to raise, AUTO
    # alone would wait on the ground until it disarms.
    if not set_mode(link, mav, AUTO) or not command(link, mav, mav.MAV_CMD_MISSION_START):
        sys.exit('ArduPilot did not start the mission')
    print('armed, mission started')

    result = follow(link, mav, count, timeout, 'ArduPilot', first=1)
    # ArduCopter does not report a landing as an item reached: it lands and
    # disarms, and the mission is over.
    if result['landed'] and result['reached'] == count - 1:
        print(f'  reached item {count} of {count}')
        result['reached'] = count
    return result


def main(argv=None):
    share = pathlib.Path(get_package_share_directory('x500_gazebo'))
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('plan', nargs='?', default=str(share / 'missions' / 'x500_square.plan'),
                    help='a QGroundControl .plan file (default: the packaged square)')
    ap.add_argument('--instance', type=int, default=0,
                    help='the ArduPilot instance to talk to (default: 0)')
    ap.add_argument('--timeout', type=float, default=300.0,
                    help='seconds to let the flight take (default: 300)')
    ap.add_argument('--upload-only', action='store_true',
                    help='upload the mission and stop, without flying it')
    args = ap.parse_args(argv)

    items = read_plan(args.plan)
    if items[-1]['command'] != MAV_CMD_NAV_LAND:
        print('the mission does not end in a landing: the vehicle will wait in the air')
    link, mav = connect(args.instance, 30)
    upload_when_ready(link, mav, for_ardupilot(items), 30)
    print(f'uploaded {len(items)} items from {args.plan}')
    if args.upload_only:
        return 0
    return report(fly(link, mav, len(items), args.timeout), len(items))


if __name__ == '__main__':
    sys.exit(main())
