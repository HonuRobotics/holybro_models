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
Start ArduCopter SITL for an X500 that is already in a running Gazebo.

ArduPilot's own sim_vehicle.py does the work; this only builds its command:

    ros2 run x500_gazebo ardupilot_sitl.py                 # the x500 in x500_ardupilot
    ros2 run x500_gazebo ardupilot_sitl.py --console --map
    ros2 run x500_gazebo ardupilot_sitl.py --instance 1

It asks for ArduCopter against the JSON interface the model's ArduPilotPlugin
speaks, with ArduPilot's defaults for a simulated copter and then the
parameters file of this package, and replaces itself with sim_vehicle.py,
whose MAVProxy prompt you are left at. ArduPilot is looked for in
--ardupilot-dir or $ARDUPILOT_DIR; see gz-maritime docs, how-to/autopilot/ardupilot-setup.

Options this does not know go to sim_vehicle.py as they are (--console,
--map, --no-mavproxy and the rest).

--print prints the command and stops: for a look at what would run, or to
run it some other way.
"""

import argparse
import os
import pathlib
import shlex
import sys

from ament_index_python.packages import get_package_share_directory

# Where the worlds of this package are on the Earth, and where the quad sits
# in them: latitude, longitude, altitude in metres, heading in degrees. The
# model spawns looking along the world's x, which is east.
HOME = '47.397971,8.546164,0,90'


def sim_vehicle(ardupilot_dir):
    """Return sim_vehicle.py and the copter defaults under a checkout, or exit saying why."""
    if not ardupilot_dir:
        sys.exit('ArduPilot not found: give --ardupilot-dir or set ARDUPILOT_DIR '
                 '(gz-maritime docs, how-to/autopilot/ardupilot-setup)')
    autotest = pathlib.Path(ardupilot_dir) / 'Tools' / 'autotest'
    tool = autotest / 'sim_vehicle.py'
    defaults = autotest / 'default_params' / 'copter.parm'
    for needed in (tool, defaults):
        if not needed.is_file():
            sys.exit(f'{needed} does not exist: is {ardupilot_dir} an ArduPilot checkout? '
                     '(gz-maritime docs, how-to/autopilot/ardupilot-setup)')
    return tool, defaults


def command(tool, defaults, params, instance, home, keep_params, extra):
    """Return the sim_vehicle.py command for one vehicle."""
    cmd = [str(tool), '-v', 'ArduCopter', '-f', 'quad', '--model', 'JSON',
           '-I', str(instance), '-l', home,
           # ArduPilot's defaults first, ours last: the last file wins.
           # `-f quad` loads copter.parm by itself as well; it is named here
           # so that the order shows, and twice is the same as once.
           f'--add-param-file={defaults}', f'--add-param-file={params}']
    # Start from the files each time, not from what the last run saved.
    cmd += [] if keep_params else ['-w']
    return cmd + list(extra)


def main(argv=None):
    share = pathlib.Path(get_package_share_directory('x500_gazebo'))
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--instance', type=int, default=0,
                    help='ArduPilot instance number; one per vehicle, each moving '
                         "ArduPilot's ports by 10 (default: 0)")
    ap.add_argument('--params', default=str(share / 'params' / 'x500_ardupilot.params'),
                    help='parameters file (default: the packaged x500_ardupilot.params)')
    ap.add_argument('--home', default=HOME, metavar='LAT,LON,ALT,HEADING',
                    help=f'where ArduPilot believes it starts (default: {HOME}, '
                         'the worlds of this package)')
    ap.add_argument('--keep-params', action='store_true',
                    help='keep the parameters the last run saved, instead of '
                         "starting from the files again (leaves out sim_vehicle.py's -w)")
    ap.add_argument('--ardupilot-dir', default=os.environ.get('ARDUPILOT_DIR'),
                    help='the ArduPilot checkout (default: $ARDUPILOT_DIR)')
    ap.add_argument('--print', action='store_true', dest='show',
                    help='print the command, and stop')
    args, extra = ap.parse_known_args(argv)

    if args.instance < 0:
        ap.error('--instance cannot be negative')
    if len(args.home.split(',')) != 4:
        ap.error(f'--home takes LAT,LON,ALT,HEADING, got {args.home!r}')
    params = pathlib.Path(args.params)
    if not params.is_file():
        sys.exit(f'cannot read the parameters file {str(params)!r}')
    tool, defaults = sim_vehicle(args.ardupilot_dir)
    cmd = command(tool, defaults, params.resolve(), args.instance, args.home,
                  args.keep_params, extra)

    if args.show:
        print(shlex.join(cmd))
        return
    os.execv(str(tool), cmd)


if __name__ == '__main__':
    main()
