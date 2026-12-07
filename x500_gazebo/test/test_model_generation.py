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
"""Generation tests for the composed model: rotors, sensors, hover margin."""

import importlib.util
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
from holybro_parts import assembly
import pytest
import yaml

GZ_SHARE = Path(get_package_share_directory('x500_gazebo'))
DESC_SHARE = Path(get_package_share_directory('x500_description'))
MODEL_XACRO = GZ_SHARE / 'model.sdf.xacro'
URDF_XACRO = DESC_SHARE / 'urdf' / 'x500.urdf.xacro'

_SCRIPT = (Path(get_package_prefix('x500_gazebo'))
           / 'lib' / 'x500_gazebo' / 'generate_bridge_config.py')
_spec = importlib.util.spec_from_file_location('bridge_gen', _SCRIPT)
bridge_gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bridge_gen)

GRAVITY = 9.81


def xacro(top_file, config_text, *args):
    """Run xacro with a temp config; return the parsed XML root and text."""
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        f.write(config_text)
        config_path = f.name
    out = subprocess.run(
        ['xacro', str(top_file), f'config_file:={config_path}', *args],
        check=True, capture_output=True, text=True, timeout=60)
    return ET.fromstring(out.stdout), out.stdout


def default_config():
    """Return the shipped default vehicle config text."""
    return (DESC_SHARE / 'config' / 'x500.yaml').read_text()


def urdf_instances(config_text):
    """(type, name) pairs of the assembled URDF for a config."""
    root, _ = xacro(URDF_XACRO, config_text)
    return [(t, n) for t, n, _ in assembly.instances(root)]


def motor_plugins(root):
    """Return the MulticopterMotorModel plugin elements."""
    return [p for p in root.iter('plugin')
            if p.get('filename') == 'gz-sim-multicopter-motor-model-system']


def test_model_generation_rotors_and_sensors():
    """Four motors with the quad_x spin sequence; flight sensors present."""
    root, text = xacro(MODEL_XACRO, default_config())
    assert 'xacro:' not in text and 'xmlns:xacro' not in text
    assert 'assembly_part' not in text and 'assembly_slot' not in text, \
        'manifest elements belong to the URDF only'
    motors = motor_plugins(root)
    assert len(motors) == 4
    by_number = {int(m.find('motorNumber').text):
                 m.find('turningDirection').text for m in motors}
    assert by_number == {0: 'ccw', 1: 'ccw', 2: 'cw', 3: 'cw'}
    sensors = {s.get('type') for s in root.iter('sensor')}
    assert sensors == {'imu', 'air_pressure', 'magnetometer', 'navsat'}


def test_hover_thrust_margin():
    """Max total thrust exceeds the default all-up weight with margin."""
    root, _ = xacro(MODEL_XACRO, default_config())
    motor = motor_plugins(root)[0]
    k = float(motor.find('motorConstant').text)
    omega_max = float(motor.find('maxRotVelocity').text)
    max_thrust = 4 * k * omega_max ** 2
    urdf_root, _ = xacro(URDF_XACRO, default_config())
    mass = sum(float(m.get('value'))
               for m in urdf_root.findall('.//inertial/mass'))
    ratio = max_thrust / (mass * GRAVITY)
    assert ratio > 1.3, f'thrust/weight {ratio:.2f} cannot hover with margin'


def test_plugin_references_survive_lumping():
    """
    Plugin joint/link refs exist in the POST-lumping converted model.

    gz's URDF conversion lumps fixed joints away, so references must be
    validated against the converted model, not the raw URDF.
    """
    sdf_root, _ = xacro(MODEL_XACRO, default_config())
    urdf_root, urdf_text = xacro(URDF_XACRO, default_config())
    joint_refs = {ref.text for ref in sdf_root.iter('jointName')}
    link_refs = {ref.text for ref in sdf_root.iter('linkName')}
    assert joint_refs and link_refs
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(urdf_text)
        urdf_path = f.name
    out = subprocess.run(['gz', 'sdf', '-p', urdf_path], check=True,
                         capture_output=True, text=True, timeout=60)
    converted = ET.fromstring(out.stdout)
    surviving_joints = {j.get('name') for j in converted.iter('joint')}
    surviving_links = {li.get('name') for li in converted.iter('link')}
    assert joint_refs <= surviving_joints, (
        f'plugin joints lumped away: {joint_refs - surviving_joints}')
    assert link_refs <= surviving_links, (
        f'plugin links lumped away: {link_refs - surviving_links}')


def test_sensor_and_bridge_topics_agree():
    """Model gz topics equal generated bridge gz topics, by construction."""
    for config in (default_config(),
                   default_config().replace('topic_namespace: x500',
                                            'topic_namespace: uav_a')):
        root, _ = xacro(MODEL_XACRO, config)
        sdf_topics = {t.text if t.text.startswith('/') else '/' + t.text
                      for t in root.iter('topic')}
        # The motor bus has no <topic>: every motor plugin subscribes to its
        # <commandSubTopic> under its <robotNamespace>.
        for motor in motor_plugins(root):
            sdf_topics.add('/' + motor.find('robotNamespace').text
                           + '/' + motor.find('commandSubTopic').text)
        entries = bridge_gen.bridge_entries(yaml.safe_load(config),
                                            urdf_instances(config))
        # /clock has no model-side <topic>; joint_states does (the plugin's),
        # so it participates in the comparison like any sensor topic.
        bridge_topics = {e['gz_topic_name'] for e in entries} - {'/clock'}
        assert sdf_topics == bridge_topics


def test_motors_follow_the_propeller_parts():
    """Emptying or swapping a rotor slot moves or drops its motor plugin."""
    cfg = yaml.safe_dump(yaml.safe_load(default_config()) | {'parts': [
        {'slot': 'rotor_3', 'type': 'none'}]}, sort_keys=False)
    root, _ = xacro(MODEL_XACRO, cfg)
    numbers = {int(m.find('motorNumber').text) for m in motor_plugins(root)}
    assert numbers == {0, 1, 2}
    # A rotor occupant renamed away from its actuator number fails loudly.
    cfg = yaml.safe_dump(yaml.safe_load(default_config()) | {'parts': [
        {'slot': 'rotor_0', 'type': 'prop_1045_ccw', 'name': 'front'}]},
        sort_keys=False)
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        f.write(cfg)
    out = subprocess.run(['xacro', str(MODEL_XACRO), f'config_file:={f.name}'],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode != 0 and 'actuator number' in out.stderr, out.stderr[-400:]


def test_sensor_frame_ids_resolve_in_tf():
    """
    Every sensor's <frame_id> names a frame TF actually carries.

    TF comes from the URDF via robot_state_publisher; gz's derived SDF scoped
    ids and the sensor wrapper links are in neither, so an unset frame_id
    yields messages no lookup_transform can resolve. The deprecated
    gz_frame_id spelling also fails this test on purpose.
    """
    config = default_config().replace('topic_namespace: x500', 'topic_namespace: uav_a')
    sdf_root, _ = xacro(MODEL_XACRO, config)
    urdf_root, _ = xacro(URDF_XACRO, config)
    urdf_links = {li.get('name') for li in urdf_root.findall('link')}
    sensors = list(sdf_root.iter('sensor'))
    assert sensors
    for sensor in sensors:
        frame = sensor.find('frame_id')
        assert frame is not None, (
            f'sensor {sensor.get("name")} sets no <frame_id>')
        prefix, _, link = frame.text.partition('/')
        assert prefix == 'uav_a' and link in urdf_links, (
            f'sensor {sensor.get("name")} publishes frame_id {frame.text!r}, '
            f'which robot_state_publisher never puts in TF for instance uav_a')


def test_model_name_follows_the_topic_namespace():
    """The model is named after the instance, so spawning it needs no rename."""
    root, _ = xacro(MODEL_XACRO, default_config())
    assert root.find('model').get('name') == 'x500'
    root, _ = xacro(MODEL_XACRO, default_config().replace(
        'topic_namespace: x500', 'topic_namespace: uav_a'))
    assert root.find('model').get('name') == 'uav_a'


def test_installed_artifacts_match_shipped_config():
    """The generated files that ship agree with the config they came from."""
    cfg = yaml.safe_load(default_config())
    installed_urdf = ET.parse(DESC_SHARE / 'urdf' / 'x500.urdf').getroot()
    instances = [(t, n) for t, n, _ in assembly.instances(installed_urdf)]
    bridge_yaml = GZ_SHARE / 'config' / 'ros_gz_bridge.yaml'
    assert yaml.safe_load(bridge_yaml.read_text()) == \
        bridge_gen.bridge_entries(cfg, instances)
    names = {n for _, n in instances}
    assert {'rotor_0', 'rotor_1', 'rotor_2', 'rotor_3', 'battery', 'gps'} <= names
    links = {li.get('name') for li in installed_urdf.findall('link')}
    assert names <= links


def _gltf_visual_rotations(urdf_path):
    """Return the rpy of every visual whose mesh is a .glb, as float triples."""
    root = ET.parse(urdf_path).getroot()
    out = []
    for visual in root.iter('visual'):
        mesh = visual.find('geometry/mesh')
        if mesh is not None and mesh.get('filename', '').endswith('.glb'):
            out.append(tuple(float(v) for v in visual.find('origin').get('rpy').split()))
    return out


def test_gltf_visuals_are_rotated_for_each_consumer():
    """Check Gazebo's URDF carries the whole glTF rotation and RViz's the yaw."""
    # A delivered .glb is in glTF's axes. RViz rolls glTF +90 degrees about x
    # as it loads, Gazebo applies nothing (Honu glTF Asset Profile, Axes), so
    # the same part needs roll 1.5708 in the URDF Gazebo merges and roll 0 in
    # the description RViz reads, with the same yaw in both.
    ros = _gltf_visual_rotations(DESC_SHARE / 'urdf' / 'x500.urdf')
    gz = _gltf_visual_rotations(GZ_SHARE / 'models' / 'x500' / 'x500.urdf')
    assert ros and len(ros) == len(gz)
    for (r_roll, r_pitch, r_yaw), (g_roll, g_pitch, g_yaw) in zip(ros, gz):
        assert (r_roll, r_pitch) == (0.0, 0.0)
        assert (g_roll, g_pitch) == (1.5708, 0.0)
        assert r_yaw == g_yaw


# The four sensors PX4's Gazebo bridge subscribes to, by the name PX4 gives
# each and the last part of its topic (PX4 v1.18.0, GZBridge.cpp).
PX4_SENSORS = {
    'imu_sensor': ('imu', 'imu'),
    'air_pressure_sensor': ('air_pressure', 'air_pressure'),
    'magnetometer_sensor': ('magnetometer', 'magnetometer'),
    'navsat_sensor': ('navsat', 'navsat'),
}


def px4_sensors(root):
    """Return the sensors of the PX4 link, by name."""
    link = [li for li in root.iter('link') if li.get('name') == 'px4_sensors']
    return {s.get('name'): s for s in link[0].findall('sensor')} if link else {}


def mentions_of_px4(root):
    """Return what in a parsed model names PX4: tags, attributes and text."""
    found = []
    for element in root.iter():
        for text in (element.tag, element.text, *element.attrib, *element.attrib.values()):
            if text and 'px4' in text.lower():
                found.append(f'<{element.tag}>: {text.strip()}')
    return found


def test_px4_variant_is_additive():
    """px4:=false generates what it always did; px4:=true only adds to it."""
    plain, plain_text = xacro(MODEL_XACRO, default_config())
    explicit, explicit_text = xacro(MODEL_XACRO, default_config(), 'px4:=false')
    assert plain_text == explicit_text
    assert not px4_sensors(plain)
    # Parsed, so comments do not count: they may name PX4 freely.
    assert not mentions_of_px4(plain), 'the default model has something of PX4 in it'
    assert mentions_of_px4(xacro(MODEL_XACRO, default_config(), 'px4:=true')[0])

    variant, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    before = {s.get('name'): s.findtext('topic') for s in plain.iter('sensor')}
    after = {s.get('name'): s.findtext('topic') for s in variant.iter('sensor')}
    assert before.items() <= after.items(), \
        'the variant lost or moved a sensor of the default model'
    assert set(after) - set(before) == set(PX4_SENSORS)
    assert len(motor_plugins(variant)) == len(motor_plugins(plain))


def test_px4_sensors_are_on_the_topics_px4_reads():
    """The variant's sensors publish exactly where PX4 subscribes."""
    for world, name in (('x500_px4', 'x500'), ('my_world', 'uav_a')):
        config = default_config().replace(
            'topic_namespace: x500', f'topic_namespace: {name}')
        root, _ = xacro(MODEL_XACRO, config, 'px4:=true', f'px4_world:={world}')
        # PX4 builds its topics from the model's name: it must be this one.
        assert root.find('model').get('name') == name
        sensors = px4_sensors(root)
        assert set(sensors) == set(PX4_SENSORS)
        for sensor_name, (sensor_type, leaf) in PX4_SENSORS.items():
            sensor = sensors[sensor_name]
            assert sensor.get('type') == sensor_type
            assert sensor.findtext('topic') == (
                f'/world/{world}/model/{name}/link/base_link/sensor/'
                f'{sensor_name}/{leaf}')
            assert sensor.findtext('always_on') == '1'
        # The motors take PX4's commands as they are.
        for plugin in motor_plugins(root):
            assert plugin.findtext('robotNamespace') == name
            assert plugin.findtext('commandSubTopic') == 'command/motor_speed'
    # The default world of the variant is the one this package ships.
    root, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    assert px4_sensors(root)['imu_sensor'].findtext('topic').startswith(
        '/world/x500_px4/model/x500/')


def test_px4_sensors_have_noise():
    """
    Every PX4 sensor that can stand still carries noise.

    PX4 takes a sensor whose value does not change for a dead one ("STALE")
    and refuses to arm, so a noiseless IMU, barometer or magnetometer on a
    vehicle at rest grounds it. The NavSat is exempt: PX4 adds its own.
    """
    root, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    sensors = px4_sensors(root)
    for name in ('imu_sensor', 'air_pressure_sensor', 'magnetometer_sensor'):
        stddevs = [float(e.text) for e in sensors[name].iter('stddev')]
        assert stddevs and all(v > 0 for v in stddevs), f'{name} has no noise'
    assert len(list(sensors['imu_sensor'].iter('stddev'))) == 6
    assert len(list(sensors['magnetometer_sensor'].iter('stddev'))) == 3


def test_px4_sensors_match_the_flight_sensors():
    """
    The second set has the rate and the noise of the first, element for element.

    But for the magnetometer's unit: PX4 reads gauss, a ROS MagneticField is
    in tesla, so the same noise is 10000 times smaller in the first set.
    """
    root, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    flight = [li for li in root.iter('link') if li.get('name') == 'flight_sensors'][0]
    first = {s.get('name'): s for s in flight.findall('sensor')}
    second = px4_sensors(root)
    for ours, theirs in (('imu', 'imu_sensor'), ('air_pressure', 'air_pressure_sensor'),
                         ('magnetometer', 'magnetometer_sensor')):
        kind = first[ours].get('type')
        assert second[theirs].get('type') == kind
        assert first[ours].findtext('update_rate') == second[theirs].findtext('update_rate')
        if kind == 'magnetometer':
            tesla = [float(e.text) for e in first[ours].iter('stddev')]
            gauss = [float(e.text) for e in second[theirs].iter('stddev')]
            assert len(tesla) == 3 and gauss == pytest.approx([1e4 * v for v in tesla])
            continue
        assert ET.canonicalize(ET.tostring(first[ours].find(kind)), strip_text=True) == \
            ET.canonicalize(ET.tostring(second[theirs].find(kind)), strip_text=True)


def gimbal_config():
    """Return the default config with the gimbal camera fitted."""
    config = yaml.safe_load(default_config())
    config['parts'].append({'slot': 'gimbal', 'type': 'gimbal_camera'})
    return yaml.safe_dump(config)


def test_gimbal_camera_looks_down():
    """Only a fitted gimbal camera has a camera, on a lens frame that looks down."""
    assert not [s for s in xacro(MODEL_XACRO, default_config())[0].iter('sensor')
                if s.get('type') == 'camera']
    root, _ = xacro(MODEL_XACRO, gimbal_config())
    camera, = [s for s in root.iter('sensor') if s.get('type') == 'camera']
    assert camera.findtext('topic') == 'x500/gimbal/image'
    assert camera.findtext('frame_id') == 'x500/gimbal_lens'
    assert camera.findtext('update_rate') == '30'
    urdf, _ = xacro(URDF_XACRO, gimbal_config())
    lens, = [j for j in urdf.iter('joint') if j.find('child').get('link') == 'gimbal_lens']
    assert [float(v) for v in lens.find('origin').get('rpy').split()] == \
        pytest.approx([0, 1.5708, 0])


def test_gps_is_10_hz_with_noise():
    """The GPS runs at 10 Hz, 1.5 m across (given in degrees) and 3 m up."""
    root, _ = xacro(MODEL_XACRO, default_config())
    gps, = [s for s in root.iter('sensor') if s.get('type') == 'navsat']
    assert gps.findtext('update_rate') == '10'
    position = gps.find('navsat/position_sensing')
    assert float(position.findtext('horizontal/noise/stddev')) * 111320 == \
        pytest.approx(1.5, abs=0.01)
    assert float(position.findtext('vertical/noise/stddev')) == 3


@pytest.mark.parametrize('world', ['x500_ground.sdf', 'x500_playground.sdf', 'x500_px4.sdf'])
def test_worlds_run_the_rendering_system(world):
    """The gimbal camera needs gz-sim-sensors-system in the world."""
    plugins = ET.parse(GZ_SHARE / 'worlds' / world).getroot().iter('plugin')
    assert 'gz-sim-sensors-system' in [p.get('filename') for p in plugins]


def test_px4_sensors_ride_on_the_root_link():
    """The PX4 link is fixed to the root link, at its origin."""
    root, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    link = [li for li in root.iter('link') if li.get('name') == 'px4_sensors'][0]
    assert link.find('pose').get('relative_to') == 'base_link'
    assert [float(v) for v in link.findtext('pose').split()] == [0.0] * 6
    joint = [j for j in root.iter('joint') if j.get('name') == 'px4_sensors_joint'][0]
    assert joint.get('type') == 'fixed'
    assert joint.findtext('parent') == 'base_link'
    assert joint.findtext('child') == 'px4_sensors'


def test_installed_px4_model_matches_a_fresh_expansion():
    """model://x500_with_px4 is the shipped config with px4:=true, for x500_px4."""
    installed = GZ_SHARE / 'models' / 'x500_with_px4'
    assert (installed / 'model.config').is_file()
    config = ET.parse(installed / 'model.config').getroot()
    assert config.findtext('name') == 'x500_with_px4'
    shipped = ET.parse(installed / 'model.sdf').getroot()
    fresh, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true', 'px4_world:=x500_px4')
    assert {n: s.findtext('topic') for n, s in px4_sensors(shipped).items()} == \
        {n: s.findtext('topic') for n, s in px4_sensors(fresh).items()}
    assert shipped.find('model').get('name') == 'x500'


# ---- ArduPilot SITL variant ------------------------------------------------

ARDUPILOT_MOTORS = 'x500-motor-command-bridge-system'


def plugins_named(root, filename):
    """Return the plugins of a parsed model loaded from one file."""
    return [p for p in root.iter('plugin') if p.get('filename') == filename]


def mentions_of(root, word):
    """Return what in a parsed model names a word: tags, attributes and text."""
    found = []
    for element in root.iter():
        for text in (element.tag, element.text, *element.attrib, *element.attrib.values()):
            if text and word in text.lower():
                found.append(f'<{element.tag}>: {text.strip()}')
    return found


def test_ardupilot_variant_is_additive():
    """ardupilot:=false generates what it always did; true only adds to it."""
    plain, plain_text = xacro(MODEL_XACRO, default_config())
    explicit, explicit_text = xacro(MODEL_XACRO, default_config(), 'ardupilot:=false')
    assert plain_text == explicit_text
    # Parsed, so comments do not count: they may name ArduPilot freely.
    assert not mentions_of(plain, 'ardupilot'), \
        'the default model has something of ArduPilot in it'

    variant, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true')
    before = {s.get('name'): s.findtext('topic') for s in plain.iter('sensor')}
    after = {s.get('name'): s.findtext('topic') for s in variant.iter('sensor')}
    assert before.items() <= after.items(), \
        'the variant lost or moved a sensor of the default model'
    assert set(after) - set(before) == {'ardupilot_imu'}
    assert len(motor_plugins(variant)) == len(motor_plugins(plain))
    assert len(plugins_named(variant, 'ArduPilotPlugin')) == 1
    assert len(plugins_named(variant, ARDUPILOT_MOTORS)) == 1


def test_each_autopilot_keeps_to_its_own_variant():
    """The PX4 model has nothing of ArduPilot, nor the ArduPilot model of PX4."""
    px4, _ = xacro(MODEL_XACRO, default_config(), 'px4:=true')
    ardupilot, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true')
    assert not mentions_of(px4, 'ardupilot')
    assert not mentions_of(ardupilot, 'px4')


def test_one_autopilot_a_model():
    """Both switches at once are refused, with a message that says why."""
    with tempfile.NamedTemporaryFile('w', suffix='.yaml') as f:
        f.write(default_config())
        f.flush()
        out = subprocess.run(
            ['xacro', str(MODEL_XACRO), f'config_file:={f.name}', 'px4:=true',
             'ardupilot:=true'], capture_output=True, text=True, timeout=60)
    assert out.returncode != 0
    assert 'one autopilot' in out.stderr


def test_ardupilot_channels_drive_the_rotors():
    """
    Channel n is rotor n, all the way to its motor.

    ArduPilotPlugin publishes channel n on the topic the bridge reads as
    actuator n, which is the motor plugin's own number; the channel's full
    scale is that motor's top speed.
    """
    for name in ('x500', 'uav_a'):
        config = default_config().replace(
            'topic_namespace: x500', f'topic_namespace: {name}')
        root, _ = xacro(MODEL_XACRO, config, 'ardupilot:=true')
        plugin, = plugins_named(root, 'ArduPilotPlugin')
        bridge, = plugins_named(root, ARDUPILOT_MOTORS)
        top_speed = {int(p.findtext('motorNumber')): float(p.findtext('maxRotVelocity'))
                     for p in motor_plugins(root)}
        joint = {int(p.findtext('motorNumber')): p.findtext('jointName')
                 for p in motor_plugins(root)}
        assert sorted(top_speed) == [0, 1, 2, 3]

        controls = {int(c.get('channel')): c for c in plugin.findall('control')}
        assert sorted(controls) == [0, 1, 2, 3]
        topics = {int(t.get('actuator')): t.text for t in bridge.findall('command_topic')}
        assert sorted(topics) == [0, 1, 2, 3]
        for number, control in controls.items():
            assert control.findtext('type') == 'COMMAND'
            assert control.findtext('cmd_topic') == f'/{name}/rotor_{number}/cmd'
            assert control.findtext('cmd_topic') == topics[number]
            assert control.findtext('jointName') == joint[number]
            # 1000 to 2000 onto 0 to the top speed, in a straight line.
            assert float(control.findtext('servo_min')) == 1000
            assert float(control.findtext('servo_max')) == 2000
            assert float(control.findtext('offset')) == 0
            assert float(control.findtext('multiplier')) == top_speed[number]


def test_ardupilot_bridge_comes_before_the_motors():
    """The bridge is loaded before the motor plugins, which read what it writes."""
    root, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true')
    order = [p.get('filename') for p in root.find('model').findall('plugin')]
    first_motor = order.index('gz-sim-multicopter-motor-model-system')
    assert order.index(ARDUPILOT_MOTORS) < first_motor


def test_ardupilot_imu_is_the_one_the_plugin_reads():
    """
    The IMU ArduPilotPlugin names exists, in the aircraft's axes, at 1000 Hz.

    The plugin takes the sensor's default topic, so the sensor must not name
    one; and it takes the readings as they come, so the sensor is rolled half
    a turn: x forward, y right, z down.
    """
    root, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true')
    plugin, = plugins_named(root, 'ArduPilotPlugin')
    link_name, sensor_name = plugin.findtext('imuName').split('::')
    link, = [li for li in root.iter('link') if li.get('name') == link_name]
    sensor, = [s for s in link.findall('sensor') if s.get('name') == sensor_name]
    assert sensor.get('type') == 'imu'
    assert sensor.find('topic') is None
    assert sensor.findtext('update_rate') == '1000'
    pose = sensor.find('pose')
    assert pose.get('degrees') == 'true'
    assert [float(v) for v in pose.text.split()] == [0, 0, 0, 180, 0, 0]
    assert plugin.findtext('lock_step') == '1'
    assert plugin.findtext('fdm_port_in') == '9002'


def test_installed_ardupilot_model_matches_a_fresh_expansion():
    """model://x500_with_ardupilot is the shipped config with ardupilot:=true."""
    installed = GZ_SHARE / 'models' / 'x500_with_ardupilot'
    config = ET.parse(installed / 'model.config').getroot()
    assert config.findtext('name') == 'x500_with_ardupilot'
    shipped = ET.parse(installed / 'model.sdf').getroot()
    fresh, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true')
    assert ET.canonicalize(ET.tostring(shipped), strip_text=True) == \
        ET.canonicalize(ET.tostring(fresh), strip_text=True)
    assert shipped.find('model').get('name') == 'x500'


def test_ardupilot_instance_moves_the_port():
    """The model listens on 9002 + 10 n, where instance n of ArduPilot sends."""
    for instance, port in ((0, 9002), (1, 9012), (3, 9032)):
        root, _ = xacro(MODEL_XACRO, default_config(), 'ardupilot:=true',
                        f'ardupilot_instance:={instance}')
        plugin, = plugins_named(root, 'ArduPilotPlugin')
        assert plugin.findtext('fdm_port_in') == str(port)
    # The number means nothing without the variant.
    plain, plain_text = xacro(MODEL_XACRO, default_config())
    assert xacro(MODEL_XACRO, default_config(), 'ardupilot_instance:=2')[1] == plain_text
