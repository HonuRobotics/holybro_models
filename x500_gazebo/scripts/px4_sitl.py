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
Start PX4 SITL on an X500 that is already in a running Gazebo.

PX4's own program connects to the simulation; this only tells it where:

    ros2 run x500_gazebo px4_sitl.py                      # x500 in the world x500_px4
    ros2 run x500_gazebo px4_sitl.py --world harbour --name uav_a --instance 1

It builds PX4's environment (the world and model to attach to, the airframe,
and every parameter of the parameters file as PX4_PARAM_<NAME>) and replaces
itself with `px4`, whose prompt you are left at. PX4 is looked for in
--px4-dir or $PX4_DIR; see docs getting-started/px4-setup.

--print-env prints that environment, one `export` a line, and stops: for a
look at what PX4 would be given, or to start PX4 some other way.
"""

import argparse
import os
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

# PX4's simulated X500: the airframe whose defaults the parameters file adds to.
AIRFRAME = '4001'

NAME = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
WORLD = re.compile(r'^[A-Za-z0-9_]+$')
PARAM = re.compile(r'^[A-Z][A-Z0-9_]*$')


def world_name(world):
    """Return a world's name, given the name or the path of its SDF file."""
    path = pathlib.Path(world)
    if path.suffix == '.sdf':
        try:
            found = ET.parse(path).getroot().find('world')
        except (OSError, ET.ParseError) as error:
            sys.exit(f'cannot read the world {world!r}: {error}')
        if found is None or not found.get('name'):
            sys.exit(f'no <world name="..."> in {world!r}')
        world = found.get('name')
    if not WORLD.match(world):
        sys.exit(f'invalid world name {world!r}: letters, digits and underscores')
    return world


def read_params(path):
    """
    Return the parameters of a file as an ordered {name: value}.

    One `NAME VALUE` a line; `#` starts a comment; blank lines are skipped.
    A value must be a number, as every PX4 parameter is.
    """
    params = {}
    try:
        lines = pathlib.Path(path).read_text().splitlines()
    except OSError as error:
        sys.exit(f'cannot read the parameters file {str(path)!r}: {error}')
    for number, line in enumerate(lines, 1):
        fields = line.split('#', 1)[0].split()
        if not fields:
            continue
        if len(fields) != 2 or not PARAM.match(fields[0]):
            sys.exit(f'{path}:{number}: expected "NAME VALUE", got {line.strip()!r}')
        try:
            float(fields[1])
        except ValueError:
            sys.exit(f'{path}:{number}: {fields[0]} is not a number: {fields[1]!r}')
        if fields[0] in params:
            sys.exit(f'{path}:{number}: {fields[0]} is given twice')
        params[fields[0]] = fields[1]
    return params


def px4_env(world, name, params):
    """Return what PX4 needs in its environment to attach to one model."""
    env = {
        # Do not start Gazebo or spawn a model: attach to this one.
        'PX4_GZ_STANDALONE': '1',
        'PX4_GZ_WORLD': world,
        'PX4_GZ_MODEL_NAME': name,
        'PX4_SYS_AUTOSTART': AIRFRAME,
    }
    env.update({f'PX4_PARAM_{key}': value for key, value in params.items()})
    return env


def px4_binary(px4_dir):
    """Return PX4's SITL binary under a checkout, or exit saying how to get it."""
    if not px4_dir:
        sys.exit('PX4 not found: give --px4-dir or set PX4_DIR '
                 '(docs getting-started/px4-setup)')
    binary = pathlib.Path(px4_dir) / 'build' / 'px4_sitl_default' / 'bin' / 'px4'
    if not binary.is_file():
        sys.exit(f'{binary} does not exist: build PX4 with `make px4_sitl_default` '
                 '(docs getting-started/px4-setup)')
    return binary


def main(argv=None):
    share = pathlib.Path(get_package_share_directory('x500_gazebo'))
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--world', default='x500_px4',
                    help='the world the model is in, by name or by its SDF file '
                         '(default: x500_px4)')
    ap.add_argument('--name', default='x500',
                    help='the model to attach to (default: x500)')
    ap.add_argument('--instance', type=int, default=0,
                    help='PX4 instance number; one per vehicle (default: 0)')
    ap.add_argument('--params', default=str(share / 'params' / 'x500_px4.params'),
                    help='parameters file (default: the packaged x500_px4.params)')
    ap.add_argument('--param', action='append', default=[], metavar='NAME=VALUE',
                    help='one more parameter, over the file; may be repeated')
    ap.add_argument('--px4-dir', default=os.environ.get('PX4_DIR'),
                    help='the PX4 checkout (default: $PX4_DIR)')
    ap.add_argument('--daemon', action='store_true',
                    help='no PX4 prompt: run in the background of this shell')
    ap.add_argument('--print-env', action='store_true',
                    help='print the environment PX4 would get, and stop')
    args = ap.parse_args(argv)

    if not NAME.match(args.name):
        ap.error(f'invalid model name {args.name!r}')
    if args.instance < 0:
        ap.error('--instance cannot be negative')
    params = read_params(args.params)
    for item in args.param:
        key, sep, value = item.partition('=')
        if not sep or not PARAM.match(key):
            ap.error(f'--param takes NAME=VALUE, got {item!r}')
        try:
            float(value)
        except ValueError:
            ap.error(f'--param {key}: not a number: {value!r}')
        params[key] = value
    env = px4_env(world_name(args.world), args.name, params)

    if args.print_env:
        for key, value in env.items():
            print(f'export {key}={value}')
        return
    binary = px4_binary(args.px4_dir)
    command = [str(binary), '-i', str(args.instance)] + (['-d'] if args.daemon else [])
    # PX4 finds its startup files from where it is run.
    os.chdir(args.px4_dir)
    os.execve(str(binary), command, dict(os.environ, **env))


if __name__ == '__main__':
    main()
