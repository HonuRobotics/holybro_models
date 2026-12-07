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
PX4 SITL: what px4_mission.py says to PX4, and what it makes of the answers.

No PX4 and no pymavlink here. An autopilot written for the test stands in
for both: it asks for the mission item by item as PX4 does, acknowledges
commands, and reports a flight. The script's clock is the test's too, so a
refusal that takes PX4 fifteen seconds takes none here.
"""

import importlib.util
import math
from pathlib import Path
import sys
import types

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest

PLAN = Path(get_package_share_directory('x500_gazebo')) / 'missions' / 'x500_square.plan'

_SCRIPT = Path(get_package_prefix('x500_gazebo')) / 'lib' / 'x500_gazebo' / 'px4_mission.py'
# The script imports mavlink_mission from beside itself.
sys.path.insert(0, str(_SCRIPT.parent))
_spec = importlib.util.spec_from_file_location('px4_mission_link', _SCRIPT)
px4_mission = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(px4_mission)
# What the script imported its waits and its MAVLink exchanges from.
mavlink_mission = sys.modules['mavlink_mission']

ARMED = 128


class Mav:
    """The MAVLink numbers the script reads from pymavlink (common.xml)."""

    MAV_MISSION_ACCEPTED = 0
    MAV_RESULT_ACCEPTED = 0
    MAV_CMD_DO_SET_MODE = 176
    MAV_CMD_COMPONENT_ARM_DISARM = 400
    MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
    MAV_MODE_FLAG_SAFETY_ARMED = ARMED
    MAV_TYPE_GCS = 6
    MAV_AUTOPILOT_INVALID = 8
    enums = {'MAV_MISSION_RESULT': {
        1: types.SimpleNamespace(name='MAV_MISSION_ERROR'),
        4: types.SimpleNamespace(name='MAV_MISSION_NO_SPACE')}}


class Message:
    """A MAVLink message: its type, who sent it and its fields."""

    def __init__(self, kind, sender=(1, 1), **fields):
        self.kind, self.sender = kind, sender
        self.__dict__.update(fields)

    def get_type(self):
        return self.kind

    def get_srcSystem(self):  # noqa: N802 pymavlink's name
        return self.sender[0]

    def get_srcComponent(self):  # noqa: N802 pymavlink's name
        return self.sender[1]


class Clock:
    """The script's time module: time passes when the script waits, not otherwise."""

    def __init__(self):
        self.now = 1000.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Autopilot:
    """
    PX4 as the script hears it, and the link to it.

    It asks for the mission one item at a time and accepts it at the end;
    it acknowledges each command with the next answer of `answers` for that
    command (accepted when it has none left); once armed it sends `flight`.
    Everything the script sends is kept in `sent`.
    """

    def __init__(self, clock, request='MISSION_REQUEST_INT', refuse_with=None,
                 answers=None, flight=()):
        self.clock, self.request, self.refuse_with = clock, request, refuse_with
        self.answers = {k: list(v) for k, v in (answers or {}).items()}
        self.flight = list(flight)
        self.target_system, self.target_component = 1, 1
        self.mav = self
        self.sent, self.inbox, self.count = [], [], 0

    # What the script sends.
    def mission_count_send(self, system, component, count, mission_type):
        self.sent.append(('count', system, component, count))
        self.count = count
        if self.refuse_with is not None:
            self.inbox.append(Message('MISSION_ACK', type=self.refuse_with))
        else:
            self.inbox.append(Message(self.request, seq=0))

    def _item(self, kind, args):
        self.sent.append((kind, *args))
        seq = args[2]
        if seq + 1 < self.count:
            self.inbox.append(Message(self.request, seq=seq + 1))
        else:
            self.inbox.append(Message('MISSION_ACK', type=Mav.MAV_MISSION_ACCEPTED))

    def mission_item_int_send(self, *args):
        self._item('item_int', args)

    def mission_item_send(self, *args):
        self._item('item', args)

    def mission_set_current_send(self, system, component, seq):
        self.sent.append(('set_current', system, component, seq))

    def heartbeat_send(self, *args):
        self.sent.append(('heartbeat', self.clock.now, *args))

    def command_long_send(self, system, component, number, confirmation, *params):
        self.sent.append(('command', number, *params))
        answers = self.answers.get(number, [])
        result = answers.pop(0) if answers else Mav.MAV_RESULT_ACCEPTED
        if result is None:
            return  # PX4 says nothing
        self.inbox.append(Message('COMMAND_ACK', command=number, result=result))
        if number == Mav.MAV_CMD_COMPONENT_ARM_DISARM and result == Mav.MAV_RESULT_ACCEPTED:
            self.inbox += self.flight

    # What the script hears.
    def recv_match(self, type=None, blocking=False, timeout=None):  # noqa: A002 pymavlink's name
        kinds = [type] if isinstance(type, str) else type
        for index, message in enumerate(self.inbox):
            if message.kind in kinds:
                self.clock.now += 0.25
                return self.inbox.pop(index)
        self.clock.now += timeout
        return None

    def commands(self, number):
        """Return the parameters of every command of a number that was sent."""
        return [sent[2:] for sent in self.sent if sent[:2] == ('command', number)]


@pytest.fixture
def clock(monkeypatch):
    """Give the script a clock that only moves when it waits."""
    clock = Clock()
    # The waits are in the module the script shares with ArduPilot's.
    monkeypatch.setattr(px4_mission, 'time', clock)
    monkeypatch.setattr(mavlink_mission, 'time', clock)
    return clock


def position(north, east, up):
    return Message('LOCAL_POSITION_NED', x=north, y=east, z=-up)


def heartbeat(armed, sender=(1, 1)):
    return Message('HEARTBEAT', sender=sender, base_mode=ARMED if armed else 0)


def a_flight(count):
    """Return what PX4 reports of a mission flown to its end: up, around, down, disarmed."""
    track = [heartbeat(True), position(0, 0, 0.2), position(0, 0, 5)]
    for seq in range(count):
        track += [position(10 * math.sin(seq), 10 * math.cos(seq), 5),
                  Message('MISSION_ITEM_REACHED', seq=seq)]
    # An item reached is reported more than once, and counted once.
    track += [Message('MISSION_ITEM_REACHED', seq=count - 1),
              position(0, 0, 0.1), heartbeat(False)]
    return track


def test_the_mission_is_sent_item_by_item_as_px4_asks(clock):
    """In order, as integers of 1e-7 degrees."""
    items = px4_mission.read_plan(PLAN)
    px4 = Autopilot(clock)
    px4_mission.upload(px4, Mav, items, 30)
    assert px4.sent[0] == ('count', 1, 1, len(items))
    sent = [s for s in px4.sent if s[0] == 'item_int']
    assert [s[3] for s in sent] == list(range(len(items)))
    for item, (_, system, component, _, frame, command, current, go_on, *rest) in zip(items, sent):
        assert (system, component) == (1, 1)
        assert (frame, command) == (item['frame'], item['command'])
        assert (current, go_on) == (0, 1), 'every item is one PX4 goes on from'
        params, (lat, lon, alt, mission_type) = rest[:4], rest[4:]
        assert all(a == b or (math.isnan(a) and math.isnan(b))
                   for a, b in zip(params, item['params']))
        assert isinstance(lat, int) and isinstance(lon, int)
        assert lat == pytest.approx(item['lat'] * 1e7, abs=0.5)
        assert lon == pytest.approx(item['lon'] * 1e7, abs=0.5)
        assert (alt, mission_type) == (item['alt'], 0)


def test_an_autopilot_that_asks_the_old_way_gets_degrees(clock):
    """MISSION_REQUEST, without _INT, is answered with latitude and longitude as floats."""
    items = px4_mission.read_plan(PLAN)
    px4 = Autopilot(clock, request='MISSION_REQUEST')
    px4_mission.upload(px4, Mav, items, 30)
    sent = [s for s in px4.sent if s[0] == 'item']
    assert len(sent) == len(items) and not [s for s in px4.sent if s[0] == 'item_int']
    assert sent[1][-4:] == (items[1]['lat'], items[1]['lon'], items[1]['alt'], 0)


def test_a_refused_mission_ends_with_px4s_reason(clock):
    """The name of the result, not its number."""
    px4 = Autopilot(clock, refuse_with=4)
    with pytest.raises(SystemExit) as stop:
        px4_mission.upload(px4, Mav, px4_mission.read_plan(PLAN), 30)
    assert str(stop.value) == 'PX4 refused the mission: MAV_MISSION_NO_SPACE'
    assert not [s for s in px4.sent if s[0] == 'set_current']


def test_an_upload_px4_never_answers_ends_in_time(clock):
    """Silence is waited out for the timeout and no longer."""
    px4 = Autopilot(clock)
    px4.mission_count_send = lambda *args: None
    started = clock.now
    with pytest.raises(SystemExit) as stop:
        px4_mission.upload(px4, Mav, px4_mission.read_plan(PLAN), 30)
    assert str(stop.value) == 'PX4 did not finish taking the mission'
    assert 30 <= clock.now - started <= 32


def test_an_item_px4_asks_for_that_the_mission_lacks_ends_the_upload(clock):
    """A mission left half done by an earlier upload shows up as this."""
    px4 = Autopilot(clock)
    px4.mission_count_send = lambda *args: px4.inbox.append(Message('MISSION_REQUEST_INT', seq=9))
    with pytest.raises(SystemExit) as stop:
        px4_mission.upload(px4, Mav, px4_mission.read_plan(PLAN), 30)
    assert 'PX4 asked for item 10' in str(stop.value)


def test_a_command_is_accepted_refused_or_unanswered(clock):
    """Its parameters are padded to seven; only its own acknowledgement counts."""
    px4 = Autopilot(clock, answers={400: [Mav.MAV_RESULT_ACCEPTED, 4, None]})
    assert px4_mission.command(px4, Mav, 400, 1) is True
    assert px4.commands(400) == [(1, 0, 0, 0, 0, 0, 0)]
    assert px4_mission.command(px4, Mav, 400, 1) is False, 'refused'
    # No answer at all, and an answer to another command: five seconds, then no.
    px4.inbox.append(Message('COMMAND_ACK', command=176, result=Mav.MAV_RESULT_ACCEPTED))
    started = clock.now
    assert px4_mission.command(px4, Mav, 400, 1) is False
    assert 5 <= clock.now - started <= 6.5


def test_a_mission_flown_to_the_end(clock, capsys):
    """Mission mode, armed, every item reached, and down: landed after having flown."""
    px4 = Autopilot(clock, flight=a_flight(6))
    result = px4_mission.fly(px4, Mav, 6, 300)
    assert result['landed'] and result['reached'] == 6
    assert result['far'] == pytest.approx(10) and result['high'] == pytest.approx(5)
    # AUTO.MISSION as PX4's custom mode, then armed.
    assert px4.commands(Mav.MAV_CMD_DO_SET_MODE) == [(1, 4, 4, 0, 0, 0, 0)]
    assert px4.commands(Mav.MAV_CMD_COMPONENT_ARM_DISARM) == [(1, 0, 0, 0, 0, 0, 0)]
    said = capsys.readouterr().out
    assert 'armed, mission started' in said
    assert [line for line in said.splitlines() if 'reached item' in line] == \
        [f'  reached item {n} of 6' for n in range(1, 7)]


def test_px4_hears_a_ground_station_all_through_the_flight(clock):
    """A heartbeat as a ground station before the first command and about every second after."""
    px4 = Autopilot(clock, flight=a_flight(40))
    px4_mission.fly(px4, Mav, 40, 300)
    beats = [s for s in px4.sent if s[0] == 'heartbeat']
    assert px4.sent[0] == beats[0]
    assert all(beat[2:4] == (Mav.MAV_TYPE_GCS, Mav.MAV_AUTOPILOT_INVALID) for beat in beats)
    gaps = [b[1] - a[1] for a, b in zip(beats[1:], beats[2:])]
    assert len(gaps) > 5 and max(gaps) <= 1.5


def test_the_track_is_printed_now_and_then(clock, capsys):
    """Where the vehicle is, every five seconds or so, not for every message."""
    px4 = Autopilot(clock, flight=a_flight(40))
    px4_mission.fly(px4, Mav, 40, 300)
    track = [line for line in capsys.readouterr().out.splitlines() if 'north' in line]
    assert 2 <= len(track) <= 6
    assert all('east' in line and 'up' in line for line in track)


def test_a_refused_mission_mode_ends_the_flight_before_arming(clock):
    """Without the mode there is nothing to arm for."""
    px4 = Autopilot(clock, answers={Mav.MAV_CMD_DO_SET_MODE: [4]})
    with pytest.raises(SystemExit) as stop:
        px4_mission.fly(px4, Mav, 6, 300)
    assert str(stop.value) == 'PX4 did not take the mission mode'
    assert px4.commands(Mav.MAV_CMD_COMPONENT_ARM_DISARM) == []


def test_arming_is_tried_again_while_the_estimator_settles(clock):
    """Refused twice, accepted the third time, a second apart."""
    px4 = Autopilot(clock, answers={Mav.MAV_CMD_COMPONENT_ARM_DISARM: [4, 4]},
                    flight=a_flight(2))
    assert px4_mission.fly(px4, Mav, 2, 300)['landed']
    assert len(px4.commands(Mav.MAV_CMD_COMPONENT_ARM_DISARM)) == 3


def test_a_px4_that_never_arms_ends_the_flight_with_where_to_look(clock):
    """Fifteen tries, then the hint."""
    px4 = Autopilot(clock, answers={Mav.MAV_CMD_COMPONENT_ARM_DISARM: [4] * 20})
    with pytest.raises(SystemExit) as stop:
        px4_mission.fly(px4, Mav, 6, 300)
    assert 'PX4 refused to arm' in str(stop.value) and 'commander check' in str(stop.value)
    assert len(px4.commands(Mav.MAV_CMD_COMPONENT_ARM_DISARM)) == 15


def test_disarming_on_the_ground_is_not_a_landing(clock, capsys):
    """PX4 gives up on a vehicle that does not take off; that is said, and is no landing."""
    never_left = [heartbeat(True), position(0, 0, 0.1)] + \
        [heartbeat(False) for _ in range(30)]
    px4 = Autopilot(clock, flight=never_left)
    result = px4_mission.fly(px4, Mav, 6, 300)
    assert not result['landed'] and result['reached'] == 0
    assert result['high'] == pytest.approx(0.1)
    assert 'PX4 disarmed without taking off' in capsys.readouterr().out


def test_a_camera_that_is_never_armed_does_not_end_the_flight(clock):
    """Its heartbeats come from the vehicle's system, and are not the autopilot's."""
    flight = a_flight(3)
    # A camera on the same system speaks up in mid air, three times.
    flight[3:3] = [heartbeat(False, sender=(1, 100))] * 3
    px4 = Autopilot(clock, flight=flight)
    result = px4_mission.fly(px4, Mav, 3, 300)
    assert result['landed'] and result['reached'] == 3


def test_a_flight_that_does_not_end_is_given_up_after_the_timeout(clock):
    """Up and never down: not landed, and no longer than asked."""
    px4 = Autopilot(clock, flight=[heartbeat(True), position(0, 0, 5)])
    started = clock.now
    result = px4_mission.fly(px4, Mav, 6, 60)
    assert not result['landed'] and result['high'] == pytest.approx(5)
    assert 60 <= clock.now - started <= 63


def pymavlink_with(px4, beats, monkeypatch):
    """Put a pymavlink in place whose connection is the autopilot; return what was dialled."""
    dialled = []
    waits = iter(beats)

    def wait_heartbeat(timeout=None):
        beat = next(waits, None)
        if beat is None:
            px4.clock.now += timeout
        return beat

    px4.wait_heartbeat = wait_heartbeat

    def mavlink_connection(address):
        dialled.append(address)
        return px4

    mavutil = types.SimpleNamespace(mavlink_connection=mavlink_connection, mavlink=Mav)
    package = types.ModuleType('pymavlink')
    package.mavutil = mavutil
    monkeypatch.setitem(sys.modules, 'pymavlink', package)
    return dialled


def test_the_link_is_to_the_autopilot_that_answers_on_the_instances_port(clock, monkeypatch):
    """Port 14540 plus the instance; a ground station heard there first is passed over."""
    px4 = Autopilot(clock)
    station = Message('HEARTBEAT', sender=(255, 190), autopilot=Mav.MAV_AUTOPILOT_INVALID)
    autopilot = Message('HEARTBEAT', sender=(3, 1), autopilot=12)
    dialled = pymavlink_with(px4, [station, autopilot], monkeypatch)
    link, mav = px4_mission.connect(2, 30)
    assert dialled == ['udpin:127.0.0.1:14542']
    assert link is px4 and mav is Mav
    assert (link.target_system, link.target_component) == (3, 1)


def test_no_px4_on_the_port_ends_with_what_to_check(clock, monkeypatch):
    """After the timeout, naming the port and the option that sets it."""
    px4 = Autopilot(clock)
    pymavlink_with(px4, [], monkeypatch)
    started = clock.now
    with pytest.raises(SystemExit) as stop:
        px4_mission.connect(1, 30)
    assert 'no PX4 heard on UDP port 14541 in 30 s' in str(stop.value)
    assert '--instance' in str(stop.value)
    assert 30 <= clock.now - started <= 31


def test_without_pymavlink_the_script_says_how_to_get_it(monkeypatch):
    """It is PX4's Python environment that has it, not this package."""
    monkeypatch.setitem(sys.modules, 'pymavlink', None)
    with pytest.raises(SystemExit) as stop:
        px4_mission.connect(0, 30)
    assert 'pymavlink is not installed' in str(stop.value)


def test_upload_only_stops_before_flying(clock, monkeypatch, capsys):
    """The packaged square by default; PX4 is sent back to its first item and not armed."""
    px4 = Autopilot(clock)
    pymavlink_with(px4, [Message('HEARTBEAT', autopilot=12)], monkeypatch)
    assert px4_mission.main(['--upload-only']) == 0
    assert px4.sent[-1] == ('set_current', 1, 1, 0)
    assert f'uploaded 6 items from {PLAN}' in capsys.readouterr().out
    assert px4.commands(Mav.MAV_CMD_COMPONENT_ARM_DISARM) == []


def test_the_exit_code_says_whether_the_mission_was_flown(clock, monkeypatch, capsys):
    """0 when every item was reached and the vehicle landed; 1 otherwise."""
    count = len(px4_mission.read_plan(PLAN))
    px4 = Autopilot(clock, flight=a_flight(count))
    pymavlink_with(px4, [Message('HEARTBEAT', autopilot=12)], monkeypatch)
    assert px4_mission.main([str(PLAN), '--instance', '1']) == 0
    said = capsys.readouterr().out
    assert f'reached {count} of {count} items' in said and 'landed and disarmed' in said

    # Landed, with one item never reached.
    px4 = Autopilot(clock, flight=a_flight(count - 1))
    pymavlink_with(px4, [Message('HEARTBEAT', autopilot=12)], monkeypatch)
    assert px4_mission.main([str(PLAN)]) == 1
    assert f'reached {count - 1} of {count} items' in capsys.readouterr().out

    # Every item reached, and still in the air when the time is up.
    still_up = a_flight(count)[:-2]
    px4 = Autopilot(clock, flight=still_up)
    pymavlink_with(px4, [Message('HEARTBEAT', autopilot=12)], monkeypatch)
    assert px4_mission.main([str(PLAN), '--timeout', '20']) == 1
    assert 'DID NOT LAND in time' in capsys.readouterr().out
