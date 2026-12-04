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
"""configure_vehicle.py: every loadout artifact from one config, at any time."""

import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import yaml

GZ_SHARE = Path(get_package_share_directory('x500_gazebo'))
DESC_SHARE = Path(get_package_share_directory('x500_description'))
TOOL = (Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo'
        / 'configure_vehicle.py')
DEFAULT_CONFIG = DESC_SHARE / 'config' / 'x500.yaml'


def configure(config_path, out_dir):
    """Run the tool; fail the test with its stderr."""
    out = subprocess.run([str(TOOL), '--config', str(config_path), '--out-dir', str(out_dir)],
                         capture_output=True, text=True, timeout=180)
    assert out.returncode == 0, f'configure_vehicle failed:\n{out.stderr}'
    return Path(out_dir)


def links(urdf_path):
    """Return the link names of a URDF file."""
    return {li.get('name') for li in ET.parse(urdf_path).getroot().findall('link')}


def test_default_config_reproduces_the_installed_artifacts(tmp_path):
    """Run on the shipped config, the tool regenerates what the build installed."""
    out = configure(DEFAULT_CONFIG, tmp_path / 'v')
    for name in ('x500.urdf', 'x500_gz.urdf', 'model.sdf', 'model.config',
                 'ros_gz_bridge.yaml', 'robot_description.yaml', 'x500.rviz'):
        assert (out / name).is_file(), f'{name} not generated'
    assert links(out / 'x500.urdf') == links(DESC_SHARE / 'urdf' / 'x500.urdf')
    assert yaml.safe_load((out / 'ros_gz_bridge.yaml').read_text()) == \
        yaml.safe_load((GZ_SHARE / 'config' / 'ros_gz_bridge.yaml').read_text())
    generated = ET.parse(out / 'model.sdf').getroot()
    installed = ET.parse(GZ_SHARE / 'models' / 'x500' / 'model.sdf').getroot()
    assert [s.get('name') for s in generated.iter('sensor')] == \
        [s.get('name') for s in installed.iter('sensor')]
    assert len(list(generated.iter('plugin'))) == len(list(installed.iter('plugin')))
    # The generated model merges the Gazebo flavoured URDF: the same links,
    # but its glTF visuals carry the roll RViz applies by itself.
    uri = next(generated.iter('include')).find('uri').text
    assert uri == f'file://{out / "x500_gz.urdf"}'
    assert links(out / 'x500_gz.urdf') == links(out / 'x500.urdf')


def test_custom_loadout_flows_to_every_artifact(tmp_path):
    """A different loadout changes URDF, model and bridge consistently."""
    cfg = yaml.safe_load(DEFAULT_CONFIG.read_text())
    cfg['parts'] = [{'slot': 'gps', 'type': 'none'},
                    {'slot': 'gimbal', 'type': 'gimbal_camera'}]
    config = tmp_path / 'custom.yaml'
    config.write_text(yaml.safe_dump(cfg, sort_keys=False))
    out = configure(config, tmp_path / 'v')
    urdf_links = links(out / 'x500.urdf')
    assert 'gimbal' in urdf_links and 'gps' not in urdf_links
    model = ET.parse(out / 'model.sdf').getroot()
    assert not [s for s in model.iter('sensor') if s.get('type') == 'navsat']
    topics = {e['ros_topic_name'] for e in
              yaml.safe_load((out / 'ros_gz_bridge.yaml').read_text())}
    assert '/x500/gps/fix' not in topics
    assert '/x500/imu' in topics


def test_mismatched_config_fails_with_the_reason(tmp_path):
    """A slot entry that matches nothing fails the tool (and so the launch)."""
    cfg = yaml.safe_load(DEFAULT_CONFIG.read_text())
    cfg['parts'] = [{'slot': 'gpss', 'type': 'none'}]
    config = tmp_path / 'custom.yaml'
    config.write_text(yaml.safe_dump(cfg, sort_keys=False))
    out = subprocess.run([str(TOOL), '--config', str(config), '--out-dir', str(tmp_path / 'v')],
                         capture_output=True, text=True, timeout=180)
    assert out.returncode != 0 and "unknown slot 'gpss'" in out.stderr, out.stderr


def test_cache_mode_prints_only_the_directory():
    """--cache writes under $ROS_HOME, keyed by the config, and prints the path only."""
    with tempfile.TemporaryDirectory() as ros_home:
        env = dict(os.environ, ROS_HOME=ros_home)
        out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache'],
                             capture_output=True, text=True, timeout=180, env=env)
        assert out.returncode == 0, out.stderr
        path = Path(out.stdout)
        assert path.is_dir() and (path / 'model.sdf').is_file()
        assert out.stdout == str(path), 'stdout must be the bare path (launch uses it)'
        assert path.parent == Path(ros_home) / 'x500_gazebo'
        # Same config, same directory: nothing piles up launch after launch.
        again = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache'],
                               capture_output=True, text=True, timeout=180, env=env)
        assert again.stdout == out.stdout


def test_name_flows_to_every_artifact(tmp_path):
    """--name renames the instance everywhere at once: model, topics, frames, bridge."""
    out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--name', 'uav_b',
                          '--out-dir', str(tmp_path / 'v')],
                         capture_output=True, text=True, timeout=180)
    assert out.returncode == 0, out.stderr
    out_dir = tmp_path / 'v'
    # The config that was used, with the name applied, sits next to the artifacts.
    used = yaml.safe_load((out_dir / 'vehicle.yaml').read_text())
    assert used['topic_namespace'] == 'uav_b'
    # The model is named after the instance...
    model = ET.parse(out_dir / 'model.sdf').getroot().find('model')
    assert model.get('name') == 'uav_b'
    assert ET.parse(out_dir / 'model.config').getroot().find('name').text == 'uav_b'
    # ...and so is every topic and frame id its plugins and sensors use.
    topics = [t.text for t in model.iter('topic')]
    assert topics and all(t.startswith('uav_b/') for t in topics), topics
    frames = [f.text for f in model.iter('frame_id')]
    assert frames and all(f.startswith('uav_b/') for f in frames), frames
    # The bridge agrees, so gz and ROS sides stay in sync.
    bridge = yaml.safe_load((out_dir / 'ros_gz_bridge.yaml').read_text())
    gz_topics = {e['gz_topic_name'] for e in bridge}
    assert '/uav_b/imu' in gz_topics and '/uav_b/joint_states' in gz_topics, gz_topics
    assert not any(t.startswith('/x500/') for t in gz_topics), gz_topics
    # RViz looks at the instance's frames.
    rviz = yaml.safe_load((out_dir / 'x500.rviz').read_text())['Visualization Manager']
    assert rviz['Global Options']['Fixed Frame'] == 'uav_b/base_link'
    assert rviz['Views']['Current']['Target Frame'] == 'uav_b/base_link'
    robot = [d for d in rviz['Displays'] if d['Class'] == 'rviz_default_plugins/RobotModel']
    assert robot and all(d['TF Prefix'] == 'uav_b' for d in robot)


def test_name_gives_each_instance_its_own_cache_directory():
    """Two names from one config never share a directory; one name always does."""
    with tempfile.TemporaryDirectory() as ros_home:
        env = dict(os.environ, ROS_HOME=ros_home)

        def cache(*extra):
            out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache', *extra],
                                 capture_output=True, text=True, timeout=180, env=env)
            assert out.returncode == 0, out.stderr
            return out.stdout

        default = cache()
        a = cache('--name', 'uav_a')
        b = cache('--name', 'uav_b')
        assert len({default, a, b}) == 3
        assert cache('--name', 'uav_a') == a
        # Without --name the config's own namespace names the instance, as before.
        model = ET.parse(Path(default) / 'model.sdf').getroot().find('model')
        assert model.get('name') == 'x500'


def test_two_instances_from_one_config_share_no_topic(tmp_path):
    """
    Two names from one config, topic overrides included, share no topic.

    A relative override goes under the instance namespace on both sides, so
    a message for one instance never reaches the other; only the fixed
    /clock remains shared.
    """
    cfg = yaml.safe_load(DEFAULT_CONFIG.read_text())
    cfg['parts'] = [{'slot': 'gps', 'type': 'gps_mast', 'topic': 'rtk'}]
    config = tmp_path / 'custom.yaml'
    config.write_text(yaml.safe_dump(cfg, sort_keys=False))
    topics = {}
    for name in ('uav_a', 'uav_b'):
        out = subprocess.run([str(TOOL), '--config', str(config), '--name', name,
                              '--out-dir', str(tmp_path / name)],
                             capture_output=True, text=True, timeout=180)
        assert out.returncode == 0, out.stderr
        model = ET.parse(tmp_path / name / 'model.sdf').getroot()
        mine = {'/' + t.text.lstrip('/') for t in model.iter('topic')}
        for entry in yaml.safe_load((tmp_path / name / 'ros_gz_bridge.yaml').read_text()):
            mine |= {entry['gz_topic_name'], entry['ros_topic_name']}
        topics[name] = mine - {'/clock'}
    a, b = topics.values()
    assert a and b and not (a & b), a & b
    assert all(t.startswith('/uav_a/') for t in a), a


def test_rejects_a_name_that_is_not_a_ros_name(tmp_path):
    """A name that cannot be a topic prefix or a namespace is refused up front."""
    for bad in ('uav-b', '2uavs', 'fleet/uav_b', ''):
        out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--name', bad,
                              '--out-dir', str(tmp_path / 'v')],
                             capture_output=True, text=True, timeout=180)
        assert out.returncode != 0, bad
        assert 'invalid instance name' in out.stderr, bad


def px4_topics(model_sdf):
    """Return the topics of the PX4 sensors of a model.sdf."""
    root = ET.parse(model_sdf).getroot()
    return sorted(s.findtext('topic') for li in root.iter('link')
                  if li.get('name') == 'px4_sensors' for s in li.findall('sensor'))


def run_tool(*args):
    """Run the tool with the default config; return the finished process."""
    return subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), *args],
                          capture_output=True, text=True, timeout=180)


def test_px4_variant_for_a_world_and_a_name(tmp_path):
    """--px4 puts the PX4 sensors on the topics of that world and instance."""
    out = run_tool('--out-dir', str(tmp_path / 'a'), '--px4', '--world', 'harbour',
                   '--name', 'uav_a')
    assert out.returncode == 0, out.stderr
    topics = px4_topics(tmp_path / 'a' / 'model.sdf')
    assert len(topics) == 4
    assert all(t.startswith('/world/harbour/model/uav_a/link/base_link/sensor/')
               for t in topics)
    # Without it, none; the rest of the artifacts are the same either way.
    out = run_tool('--out-dir', str(tmp_path / 'b'), '--name', 'uav_a')
    assert out.returncode == 0, out.stderr
    assert px4_topics(tmp_path / 'b' / 'model.sdf') == []
    for name in ('x500.urdf', 'ros_gz_bridge.yaml', 'vehicle.yaml'):
        assert (tmp_path / 'a' / name).read_text() == (tmp_path / 'b' / name).read_text()


def test_px4_world_name_is_read_from_a_world_file(tmp_path):
    """--world takes a world's SDF file and uses the name inside it."""
    world = tmp_path / 'anything.sdf'
    world.write_text('<sdf version="1.12"><world name="reef_7"/></sdf>')
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4', '--world', str(world))
    assert out.returncode == 0, out.stderr
    assert all(t.startswith('/world/reef_7/model/x500/')
               for t in px4_topics(tmp_path / 'v' / 'model.sdf'))
    # A .world file is a world's file too, and so is any other file there is.
    for number, file_name in enumerate(('harbour.world', 'harbour.xml')):
        world = tmp_path / file_name
        world.write_text(f'<sdf version="1.12"><world name="quay_{number}"/></sdf>')
        out_dir = tmp_path / f'w{number}'
        out = run_tool('--out-dir', str(out_dir), '--px4', '--world', str(world))
        assert out.returncode == 0, out.stderr
        assert all(t.startswith(f'/world/quay_{number}/model/x500/')
                   for t in px4_topics(out_dir / 'model.sdf'))


def test_px4_refusals(tmp_path):
    """--px4 without a world, a world with no name, and a bad name all refuse."""
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4')
    assert out.returncode != 0 and '--world' in out.stderr
    # A world without --px4 would be ignored: say so instead.
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--world', 'harbour')
    assert out.returncode != 0 and 'only used with --px4' in out.stderr
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4',
                   '--world', str(tmp_path / 'no.world'))
    assert out.returncode != 0 and 'cannot read' in out.stderr
    empty = tmp_path / 'empty.sdf'
    empty.write_text('<sdf version="1.12"/>')
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4', '--world', str(empty))
    assert out.returncode != 0 and 'no <world' in out.stderr
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4', '--world', str(tmp_path / 'no.sdf'))
    assert out.returncode != 0 and 'cannot read' in out.stderr
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4', '--world', 'a world')
    assert out.returncode != 0 and 'invalid world name' in out.stderr
    assert not (tmp_path / 'v' / 'model.sdf').exists()


def test_px4_cache_is_per_world():
    """The cached directory of a PX4 variant differs by world and from the plain one."""
    with tempfile.TemporaryDirectory() as home:
        env = dict(os.environ, ROS_HOME=home)

        def cached(*args):
            out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache', *args],
                                 capture_output=True, text=True, timeout=180, env=env)
            assert out.returncode == 0, out.stderr
            return out.stdout

        plain = cached()
        a = cached('--px4', '--world', 'a')
        b = cached('--px4', '--world', 'b')
        assert len({plain, a, b}) == 3
        assert cached('--px4', '--world', 'a') == a
        assert px4_topics(Path(plain) / 'model.sdf') == []
        assert all('/world/b/' in t for t in px4_topics(Path(b) / 'model.sdf'))


def ardupilot_topics(model_sdf):
    """Return the topics ArduPilotPlugin publishes its channels on, in a model.sdf."""
    root = ET.parse(model_sdf).getroot()
    return sorted(c.findtext('cmd_topic') for p in root.iter('plugin')
                  if p.get('filename') == 'ArduPilotPlugin' for c in p.findall('control'))


def test_ardupilot_variant_for_a_name(tmp_path):
    """--ardupilot adds the plugin, its channels under the instance's name."""
    out = run_tool('--out-dir', str(tmp_path / 'a'), '--ardupilot', '--name', 'uav_a')
    assert out.returncode == 0, out.stderr
    assert ardupilot_topics(tmp_path / 'a' / 'model.sdf') == \
        [f'/uav_a/rotor_{n}/cmd' for n in range(4)]
    # Without it, none; the rest of the artifacts are the same either way.
    out = run_tool('--out-dir', str(tmp_path / 'b'), '--name', 'uav_a')
    assert out.returncode == 0, out.stderr
    assert ardupilot_topics(tmp_path / 'b' / 'model.sdf') == []
    for name in ('x500.urdf', 'ros_gz_bridge.yaml', 'vehicle.yaml'):
        assert (tmp_path / 'a' / name).read_text() == (tmp_path / 'b' / name).read_text()


def test_one_autopilot_is_asked_for(tmp_path):
    """--px4 with --ardupilot is refused: a model flies under one autopilot."""
    out = run_tool('--out-dir', str(tmp_path / 'v'), '--px4', '--world', 'a', '--ardupilot')
    assert out.returncode != 0 and 'one autopilot' in out.stderr
    assert not (tmp_path / 'v').exists()


def test_ardupilot_cache_is_its_own():
    """The cached directory of the ArduPilot variant is not the plain one's, nor PX4's."""
    with tempfile.TemporaryDirectory() as home:
        env = dict(os.environ, ROS_HOME=home)

        def cached(*args):
            out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache', *args],
                                 capture_output=True, text=True, timeout=180, env=env)
            assert out.returncode == 0, out.stderr
            return out.stdout

        plain = cached()
        ardupilot = cached('--ardupilot')
        assert len({plain, ardupilot, cached('--px4', '--world', 'a')}) == 3
        assert cached('--ardupilot') == ardupilot
        assert ardupilot_topics(Path(plain) / 'model.sdf') == []
        assert len(ardupilot_topics(Path(ardupilot) / 'model.sdf')) == 4


def ardupilot_port(model_sdf):
    """Return the UDP port the ArduPilotPlugin of a model.sdf listens on."""
    root = ET.parse(model_sdf).getroot()
    plugin, = [p for p in root.iter('plugin') if p.get('filename') == 'ArduPilotPlugin']
    return int(plugin.findtext('fdm_port_in'))


def test_ardupilot_instances_have_their_own_ports(tmp_path):
    """--instance n is ArduPilot's instance n: port 9002 + 10 n; without it, 0."""
    out = run_tool('--out-dir', str(tmp_path / 'a'), '--ardupilot')
    assert out.returncode == 0, out.stderr
    assert ardupilot_port(tmp_path / 'a' / 'model.sdf') == 9002
    out = run_tool('--out-dir', str(tmp_path / 'b'), '--ardupilot', '--instance', '2',
                   '--name', 'uav_b')
    assert out.returncode == 0, out.stderr
    assert ardupilot_port(tmp_path / 'b' / 'model.sdf') == 9022
    # The instance is ArduPilot's alone, and it starts at 0.
    out = run_tool('--out-dir', str(tmp_path / 'c'), '--instance', '1')
    assert out.returncode != 0 and 'only used with --ardupilot' in out.stderr
    out = run_tool('--out-dir', str(tmp_path / 'c'), '--ardupilot', '--instance', '-1')
    assert out.returncode != 0 and 'cannot be negative' in out.stderr


def test_ardupilot_cache_is_per_instance():
    """Two instances of one loadout do not share a cached directory."""
    with tempfile.TemporaryDirectory() as home:
        env = dict(os.environ, ROS_HOME=home)

        def cached(*args):
            out = subprocess.run([str(TOOL), '--config', str(DEFAULT_CONFIG), '--cache', *args],
                                 capture_output=True, text=True, timeout=180, env=env)
            assert out.returncode == 0, out.stderr
            return out.stdout

        first = cached('--ardupilot')
        second = cached('--ardupilot', '--instance', '1')
        assert first != second
        assert cached('--ardupilot', '--instance', '0') == first
        assert ardupilot_port(Path(second) / 'model.sdf') == 9012
