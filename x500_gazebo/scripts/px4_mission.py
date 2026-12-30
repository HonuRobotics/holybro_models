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
which PX4's Python environment has (gz-maritime docs, tutorials/autopilot/px4-setup).
"""

import argparse
import pathlib
import sys
import time

from ament_index_python.packages import get_package_share_directory
# The names tests and users of this script know it by.
from mavlink_mission import (command, follow, from_autopilot,  # noqa: F401
                             item_asked_for, MAV_CMD_NAV_LAND, MAV_CMD_NAV_TAKEOFF,
                             MAV_CMD_NAV_WAYPOINT, MAV_FRAME_GLOBAL_RELATIVE_ALT,
                             metres_from, pymavlink, read_plan, report, upload,
                             wait_for_autopilot)

# PX4's custom mode for AUTO.MISSION: main mode 4, sub mode 4.
PX4_MAIN_AUTO = 4
PX4_SUB_MISSION = 4
# PX4's "onboard" MAVLink link of instance n sends to this port plus n.
ONBOARD_PORT = 14540


def connect(instance, timeout):
    """Return a MAVLink connection to a PX4 instance, after its autopilot's heartbeat."""
    mavutil = pymavlink(
        'source the PX4 environment (gz-maritime docs, tutorials/autopilot/px4-setup)')
    link = mavutil.mavlink_connection(f'udpin:127.0.0.1:{ONBOARD_PORT + instance}')
    if wait_for_autopilot(link, mavutil, timeout):
        return link, mavutil.mavlink
    sys.exit(f'no PX4 heard on UDP port {ONBOARD_PORT + instance} in {timeout:.0f} s: '
             'is px4_sitl.py running with this --instance?')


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

    return follow(link, mav, count, timeout, 'PX4', heartbeat)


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
    # Back to the first item. PX4 keeps a mission and how far it got across
    # restarts, and takes the same one uploaded again for the one it already
    # finished: armed, it reports "Mission finished" and never leaves the
    # ground. MAVLink has a command in place of this message,
    # MAV_CMD_DO_SET_MISSION_CURRENT; PX4 v1.18.0 does not take it, so the
    # message it is.
    link.mav.mission_set_current_send(link.target_system, link.target_component, 0)
    print(f'uploaded {len(items)} items from {args.plan}')
    if args.upload_only:
        return 0
    return report(fly(link, mav, len(items), args.timeout), len(items))


if __name__ == '__main__':
    sys.exit(main())
