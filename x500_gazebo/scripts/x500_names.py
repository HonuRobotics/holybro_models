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
What a vehicle's name and a world's name may be, for the tools of this package.

Not a tool: configure_vehicle.py and px4_sitl.py import it from beside them.
"""

import pathlib
import re
import sys
import xml.etree.ElementTree as ET

# An instance name is a Gazebo model name, a topic prefix, a ROS namespace
# and a TF prefix at once, so it is held to the strictest of those.
NAME = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')

# A world's name goes into the PX4 sensors' topics.
WORLD = re.compile(r'^[A-Za-z0-9_]+$')
# What is taken for a world's file whether or not it exists.
WORLD_FILES = ('.sdf', '.world')


def world_name(world):
    """
    Return a world's name, given the name or the path of its SDF file.

    A file is anything ending in .sdf or .world, and any other existing file
    that could not be a name. Exits with a message on a file that cannot be
    read, has no world in it, or a name that is not one.
    """
    path = pathlib.Path(world)
    if path.suffix in WORLD_FILES or (not WORLD.match(world) and path.is_file()):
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
