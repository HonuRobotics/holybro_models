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
"""PX4 SITL: the parameters file against the model, and px4_sitl.py's environment."""

import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest

GZ_SHARE = Path(get_package_share_directory('x500_gazebo'))
DESC_SHARE = Path(get_package_share_directory('x500_description'))
PARAMS = GZ_SHARE / 'params' / 'x500_px4.params'
TOOL = Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo' / 'px4_sitl.py'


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


def run_tool(*args, env=None):
    """Run px4_sitl.py; return the finished process."""
    return subprocess.run([str(TOOL), *args], capture_output=True, text=True,
                          timeout=60, env=env)


def exports(text):
    """Return the `export NAME=VALUE` lines of a text as a dict."""
    return dict(line[len('export '):].split('=', 1)
                for line in text.splitlines() if line.startswith('export '))


def position_in_base(urdf, link):
    """
    Return the x and y of a link in base_link.

    Walks the joints up from the link (a rotor hangs from a slot frame, which
    hangs from the airframe), adding offsets; none of them may be rotated,
    or adding would be wrong.
    """
    by_child = {j.find('child').get('link'): j for j in urdf.findall('joint')}
    x = y = 0.0
    while link != 'base_link':
        assert link in by_child, f'{link} is not connected to base_link'
        origin = by_child[link].find('origin')
        if origin is not None:
            assert [float(v) for v in origin.get('rpy', '0 0 0').split()] == [0.0] * 3, \
                f'the joint above {link} is rotated'
            dx, dy, _ = (float(v) for v in origin.get('xyz', '0 0 0').split())
            x, y = x + dx, y + dy
        link = by_child[link].find('parent').get('link')
    return x, y


def test_rotor_positions_match_the_model():
    """
    The control allocation's rotor positions are where the model's rotors are.

    PX4's body frame is x forward, y right, and the model's is x forward, y
    left, so PX = x and PY = -y of each rotor joint. A model whose arms change
    without this file following flies with the wrong torque arms.
    """
    urdf = ET.parse(DESC_SHARE / 'urdf' / 'x500.urdf').getroot()
    given = params()
    for number in range(4):
        x, y = position_in_base(urdf, f'rotor_{number}')
        assert given[f'CA_ROTOR{number}_PX'] == pytest.approx(x, abs=1e-4)
        assert given[f'CA_ROTOR{number}_PY'] == pytest.approx(-y, abs=1e-4)


def test_rotor_order_and_spin_are_px4s():
    """
    Rotor n is where PX4's quad X has it, turning the way PX4 expects.

    PX4's simulated X500 (airframe 4001_gz_x500) has rotors 0 and 1, front
    right and rear left, turning counter clockwise (a positive CA_ROTORn_KM)
    and 2 and 3, front left and rear right, clockwise. The parameters file
    leaves KM to the airframe, so the model must agree with it.
    """
    given = params()
    # (forward, to the right) of each rotor, by sign
    expected = {0: (1, 1), 1: (-1, -1), 2: (1, -1), 3: (-1, 1)}
    for number, (forward, right) in expected.items():
        assert given[f'CA_ROTOR{number}_PX'] * forward > 0
        assert given[f'CA_ROTOR{number}_PY'] * right > 0
    sdf = ET.parse(GZ_SHARE / 'models' / 'x500_with_px4' / 'model.sdf').getroot()
    spin = {int(p.findtext('motorNumber')): p.findtext('turningDirection')
            for p in sdf.iter('plugin')
            if p.get('filename') == 'gz-sim-multicopter-motor-model-system'}
    assert spin == {0: 'ccw', 1: 'ccw', 2: 'cw', 3: 'cw'}
    assert not any(name.endswith('_KM') for name in given)


def test_motor_range_is_px4s():
    """PX4's airframe commands up to 1000 rad/s; the motors must go that far."""
    sdf = ET.parse(GZ_SHARE / 'models' / 'x500_with_px4' / 'model.sdf').getroot()
    limits = [float(p.findtext('maxRotVelocity')) for p in sdf.iter('plugin')
              if p.get('filename') == 'gz-sim-multicopter-motor-model-system']
    assert limits == [1000.0] * 4


def test_environment_for_the_default_vehicle():
    """With no arguments: x500 in the world x500_px4, with the packaged parameters."""
    out = run_tool('--print-env')
    assert out.returncode == 0, out.stderr
    env = exports(out.stdout)
    assert env['PX4_GZ_STANDALONE'] == '1'
    assert env['PX4_GZ_WORLD'] == 'x500_px4'
    assert env['PX4_GZ_MODEL_NAME'] == 'x500'
    assert env['PX4_SYS_AUTOSTART'] == '4001'
    for name, value in params().items():
        assert float(env[f'PX4_PARAM_{name}']) == value
    assert len(env) == 5 + len(params())


def test_gz_ip_is_this_computer_unless_set():
    """PX4 is told Gazebo is on this computer; a GZ_IP already set is kept."""
    without = {k: v for k, v in os.environ.items() if k != 'GZ_IP'}
    out = run_tool('--print-env', env=without)
    assert out.returncode == 0, out.stderr
    assert exports(out.stdout)['GZ_IP'] == '127.0.0.1'
    out = run_tool('--print-env', env=dict(without, GZ_IP='192.168.7.2'))
    assert out.returncode == 0, out.stderr
    assert exports(out.stdout)['GZ_IP'] == '192.168.7.2'


def test_environment_for_another_vehicle(tmp_path):
    """The world by its file, another name, another file and one more parameter."""
    world = tmp_path / 'w.sdf'
    world.write_text('<sdf version="1.12"><world name="harbour"/></sdf>')
    mine = tmp_path / 'mine.params'
    mine.write_text('# mine\nMPC_XY_CRUISE 3   # slower\n\nNAV_DLL_ACT 2\n')
    out = run_tool('--print-env', '--world', str(world), '--name', 'uav_a',
                   '--params', str(mine), '--param', 'NAV_DLL_ACT=0',
                   '--param', 'MIS_TAKEOFF_ALT=4.5')
    assert out.returncode == 0, out.stderr
    env = exports(out.stdout)
    assert env['PX4_GZ_WORLD'] == 'harbour'
    assert env['PX4_GZ_MODEL_NAME'] == 'uav_a'
    # The same rule as configure_vehicle.py: a .world file is a world's file.
    world = tmp_path / 'w.world'
    world.write_text('<sdf version="1.12"><world name="quay"/></sdf>')
    out = run_tool('--print-env', '--world', str(world))
    assert out.returncode == 0, out.stderr
    assert exports(out.stdout)['PX4_GZ_WORLD'] == 'quay'
    assert {k: v for k, v in env.items() if k.startswith('PX4_PARAM_')} == {
        'PX4_PARAM_MPC_XY_CRUISE': '3', 'PX4_PARAM_NAV_DLL_ACT': '0',
        'PX4_PARAM_MIS_TAKEOFF_ALT': '4.5'}


def test_refusals(tmp_path):
    """What cannot work is refused, with the reason, before PX4 is touched."""
    bad = tmp_path / 'bad.params'
    cases = (
        ('MPC_XY_CRUISE fast\n', 'not a number'),
        ('MPC_XY_CRUISE\n', 'expected "NAME VALUE"'),
        ('mpc_xy_cruise 3\n', 'expected "NAME VALUE"'),
        ('A 1\nA 2\n', 'given twice'),
    )
    for text, reason in cases:
        bad.write_text(text)
        out = run_tool('--print-env', '--params', str(bad))
        assert out.returncode != 0 and reason in out.stderr, (text, out.stderr)
    out = run_tool('--print-env', '--params', str(tmp_path / 'none.params'))
    assert out.returncode != 0 and 'cannot read' in out.stderr
    out = run_tool('--print-env', '--param', 'NAV_DLL_ACT')
    assert out.returncode != 0 and 'NAME=VALUE' in out.stderr
    out = run_tool('--print-env', '--param', 'NAV_DLL_ACT=off')
    assert out.returncode != 0 and 'not a number' in out.stderr
    out = run_tool('--print-env', '--name', '9lives')
    assert out.returncode != 0 and 'invalid model name' in out.stderr
    out = run_tool('--print-env', '--world', 'two words')
    assert out.returncode != 0 and 'invalid world name' in out.stderr
    out = run_tool('--print-env', '--instance', '-1')
    assert out.returncode != 0 and 'negative' in out.stderr


def test_says_where_px4_should_be(tmp_path):
    """With no PX4 to run, it says how to get one, and does not start anything."""
    import os
    env = {k: v for k, v in os.environ.items() if k != 'PX4_DIR'}
    out = run_tool(env=env)
    assert out.returncode != 0 and 'PX4_DIR' in out.stderr
    out = run_tool('--px4-dir', str(tmp_path), env=env)
    assert out.returncode != 0 and 'make px4_sitl_default' in out.stderr
