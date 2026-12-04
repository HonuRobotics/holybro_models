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
What ArduCopter SITL is told about the X500 agrees with the model.

No ArduPilot runs here: the parameters file is held to the generated model,
and ardupilot_sitl.py to the command it must build.
"""

import math
import os
from pathlib import Path
import shlex
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest

GZ_SHARE = Path(get_package_share_directory('x500_gazebo'))
DESC_SHARE = Path(get_package_share_directory('x500_description'))
PARAMS = GZ_SHARE / 'params' / 'x500_ardupilot.params'
MODEL = GZ_SHARE / 'models' / 'x500_with_ardupilot' / 'model.sdf'
TOOL = Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo' / 'ardupilot_sitl.py'
GRAVITY = 9.81
# ArduCopter's defaults for the lowest and the highest output it flies with,
# as fractions of the band (MOT_SPIN_MIN and MOT_SPIN_MAX).
SPIN_MIN, SPIN_MAX = 0.15, 0.95


def params():
    """Return the packaged parameters as {name: float}."""
    out = {}
    for line in PARAMS.read_text().splitlines():
        fields = line.split('#', 1)[0].split()
        if fields:
            assert len(fields) == 2, f'not "NAME VALUE": {line!r}'
            assert fields[0] not in out, f'{fields[0]} given twice'
            out[fields[0]] = float(fields[1])
    return out


def motors():
    """Return the motor plugins of the ArduPilot model, by motor number."""
    sdf = ET.parse(MODEL).getroot()
    return {int(p.findtext('motorNumber')): p for p in sdf.iter('plugin')
            if p.get('filename') == 'gz-sim-multicopter-motor-model-system'}


def run_tool(*args, env=None):
    """Run ardupilot_sitl.py; return the finished process."""
    return subprocess.run([str(TOOL), *args], capture_output=True, text=True,
                          timeout=60, env=env)


def checkout(tmp_path):
    """Return a directory that looks enough like an ArduPilot checkout."""
    defaults = tmp_path / 'ardupilot' / 'Tools' / 'autotest' / 'default_params'
    defaults.mkdir(parents=True)
    (defaults / 'copter.parm').write_text('FRAME_CLASS 1\n')
    (defaults.parent / 'sim_vehicle.py').write_text('#!/usr/bin/env python3\n')
    return tmp_path / 'ardupilot'


def test_frame_is_the_models():
    """
    A quad in X, with each rotor where ArduCopter's motor is, turning its way.

    ArduCopter's quad X: motor 1 front right and 2 rear left, counter
    clockwise; 3 front left and 4 rear right, clockwise. Channel n is motor
    n + 1 and drives rotor n, so rotor n must be there and turn that way: a
    quad whose motors are crossed flips on take off.
    """
    given = params()
    assert given['FRAME_CLASS'] == 1 and given['FRAME_TYPE'] == 1
    urdf = ET.parse(DESC_SHARE / 'urdf' / 'x500.urdf').getroot()
    by_child = {j.find('child').get('link'): j for j in urdf.findall('joint')}

    def position(link):
        x = y = 0.0
        while link != 'base_link':
            origin = by_child[link].find('origin')
            if origin is not None:
                assert [float(v) for v in origin.get('rpy', '0 0 0').split()] == [0.0] * 3
                dx, dy, _ = (float(v) for v in origin.get('xyz', '0 0 0').split())
                x, y = x + dx, y + dy
            link = by_child[link].find('parent').get('link')
        return x, y

    # (forward, to the left) of each rotor by sign, and its spin
    expected = {0: (1, -1, 'ccw'), 1: (-1, 1, 'ccw'), 2: (1, 1, 'cw'), 3: (-1, -1, 'cw')}
    found = motors()
    assert sorted(found) == sorted(expected)
    for number, (forward, left, spin) in expected.items():
        x, y = position(f'rotor_{number}')
        assert x * forward > 0 and y * left > 0, f'rotor_{number} is at {x}, {y}'
        assert found[number].findtext('turningDirection') == spin


def test_output_band_is_the_plugins():
    """The lowest and the highest output ArduCopter gives are the ends the plugin maps."""
    given = params()
    plugin, = [p for p in ET.parse(MODEL).getroot().iter('plugin')
               if p.get('filename') == 'ArduPilotPlugin']
    controls = plugin.findall('control')
    assert len(controls) == 4
    for control in controls:
        assert float(control.findtext('servo_min')) == given['MOT_PWM_MIN']
        assert float(control.findtext('servo_max')) == given['MOT_PWM_MAX']


def test_thrust_curve_is_the_motor_models():
    """
    Thrust goes with the square of the output, and the hover throttle follows.

    The motor model's thrust is its constant times the speed squared, and
    the speed is the output in a straight line: an exponent of 1. The hover
    throttle is then what holds the model's weight, through ArduCopter's own
    scaling of its output band. A heavier model without this file following
    starts its first take off too low.
    """
    given = params()
    assert given['MOT_THST_EXPO'] == 1.0
    urdf = ET.parse(DESC_SHARE / 'urdf' / 'x500.urdf').getroot()
    mass = sum(float(m.get('value')) for m in urdf.iter('mass'))
    found = motors()
    constant = float(found[0].findtext('motorConstant'))
    top_speed = float(found[0].findtext('maxRotVelocity'))
    hover_speed = math.sqrt(mass * GRAVITY / (4 * constant))
    output = hover_speed / top_speed
    hover = ((output - SPIN_MIN) / (SPIN_MAX - SPIN_MIN)) ** 2
    assert given['MOT_THST_HOVER'] == pytest.approx(hover, abs=0.03)


def test_command_for_the_default_vehicle(tmp_path):
    """It asks for ArduCopter on the JSON interface, ArduPilot's defaults, then our file."""
    ardupilot = checkout(tmp_path)
    out = run_tool('--print', '--ardupilot-dir', str(ardupilot))
    assert out.returncode == 0, out.stderr
    cmd = shlex.split(out.stdout)
    assert cmd[0] == str(ardupilot / 'Tools' / 'autotest' / 'sim_vehicle.py')
    assert cmd[cmd.index('-v') + 1] == 'ArduCopter'
    assert cmd[cmd.index('--model') + 1] == 'JSON'
    assert cmd[cmd.index('-I') + 1] == '0'
    files = [a.split('=', 1)[1] for a in cmd if a.startswith('--add-param-file=')]
    assert [Path(f).name for f in files] == ['copter.parm', 'x500_ardupilot.params']
    assert Path(files[1]).resolve() == PARAMS.resolve()
    assert '-w' in cmd


def test_command_for_another_vehicle(tmp_path):
    """Another instance, file and home; what it does not know goes through."""
    ardupilot = checkout(tmp_path)
    mine = tmp_path / 'mine.params'
    mine.write_text('FRAME_CLASS 1\n')
    out = run_tool('--print', '--ardupilot-dir', str(ardupilot), '--instance', '2',
                   '--params', str(mine), '--home', '1,2,3,4', '--keep-params',
                   '--console', '--map')
    assert out.returncode == 0, out.stderr
    cmd = shlex.split(out.stdout)
    assert cmd[cmd.index('-I') + 1] == '2'
    assert cmd[cmd.index('-l') + 1] == '1,2,3,4'
    assert f'--add-param-file={mine}' in cmd
    assert '-w' not in cmd
    assert cmd[-2:] == ['--console', '--map']


def test_ardupilot_is_found_or_said_missing(tmp_path):
    """$ARDUPILOT_DIR is used; without one, or with a wrong one, it says so."""
    ardupilot = checkout(tmp_path)
    without = {k: v for k, v in os.environ.items() if k != 'ARDUPILOT_DIR'}
    out = run_tool('--print', env=dict(without, ARDUPILOT_DIR=str(ardupilot)))
    assert out.returncode == 0, out.stderr
    out = run_tool('--print', env=without)
    assert out.returncode != 0 and 'ARDUPILOT_DIR' in out.stderr
    out = run_tool('--print', '--ardupilot-dir', str(tmp_path / 'nothing'))
    assert out.returncode != 0 and 'does not exist' in out.stderr
    out = run_tool('--print', '--ardupilot-dir', str(ardupilot), '--instance', '-1')
    assert out.returncode != 0
