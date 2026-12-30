# Reference

## Config schema

The vehicle config is one YAML document:

```yaml
topic_namespace: x500
base: {type: x500_airframe, name: base_link}
parts:
  - {slot: gimbal, type: gimbal_camera}
```

- `topic_namespace`: the prefix of every part topic, `/<topic_namespace>/<part name>/...`. The launch sets it to the instance's `name`.
- `base`: the root part everything hangs off.
- `parts`: the parts to fit, as slot entries and free placements.

Every key is documented in the source, in [`assembly.xacro`](https://github.com/HonuRobotics/holybro_models/blob/lyrical/holybro_parts/urdf/assembly.xacro).

### Fitting a part

Entries under `parts:` come in two shapes. A **slot entry** drops a part
into a slot some part already declares; a **free placement** has no
`slot:` key and bolts the part to a parent at a pose you give.

```yaml
parts:
  - {slot: gps, type: gps_mast, topic: rtk}
  - {type: battery_4s, name: battery_aft, xyz: "-0.09 0 -0.045", rpy: "0 0 0"}
```

- `slot` and `type`: the slot to fill and what goes in it, or `none` to leave it empty.
- `of`: the instance that carries the slot, when it is not the base.
- `name`, `xyz` and `rpy`: a free placement's name and pose on its `parent`, which is the base unless given.
- `topic`: renames the topics of a part that has them.

Instance names must be unique across the vehicle.

```{warning}
The instance key is `of:`, not `on:`. YAML reads a bare `on` as the
boolean `true`, so the build or the launch refuses the entry.
```

### Ad hoc slots

Entries under `slots:` add a mount point that no part declares, which is
then filled like any other:

```yaml
slots:
  - {of: base_link, name: camera, xyz: "0.12 0 0.02", rpy: "0 0 0"}
```

### Errors

A key outside the schema is reported as a typo rather than ignored, and
the message names the offending key alongside the ones that were
expected. Any error fails the build or the launch instead of producing a
half assembled vehicle.

## Parts catalog

| Type | What | Notes |
|---|---|---|
| `x500_airframe` | X500 V2 frame kit as one body | the assembly root; declares every slot |
| `prop_1045_ccw`, `prop_1045_cw` | 1045 propellers with the 2216 motor bell | carry the drive table; continuous joints |
| `battery_4s` | 4S 5000 mAh LiPo pack | hangs below the battery pad |
| `companion_computer` | Raspberry Pi 5 on standoffs | on the top plate |
| `gps_mast` | Holybro GPS mount with an M10 puck | `antenna` frame carries the NavSat |
| `gimbal_camera` | SIYI A8 mini gimbal camera | under the payload rails |

## Topics

See the X500 [Sensors](../vehicles/x500/sensors.md) and
[Actuators](../vehicles/x500/actuators.md) pages. `<name>` is the
instance name. `/clock`, `/<name>/joint_states` and
`/<name>/command/motor_speed` are always bridged; every part topic follows
`/<name>/<part>/<suffix>` on both sides, and a per part override goes
under the name unless it starts with a slash.

## Packages

| Package | Purpose |
|---|---|
| `holybro_parts` | the part library, the assembly dispatcher and the config check |
| `x500_description` | the X500 assembled from the parts; RViz view |
| `x500_gazebo` | composed Gazebo model, worlds, sim launch, generated bridge |

## Starter scripts

Used in [Fly the X500 with ArduPilot](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-ardupilot.html) and [Fly the X500 with PX4](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-px4.html).

### What `ardupilot_sitl.py` does

It runs ArduPilot's `sim_vehicle.py`; `--print` shows the command without
running it:

```
sim_vehicle.py -v ArduCopter -f quad --model JSON -I 0 -l 47.397971,8.546164,0,90 \
  --add-param-file=<ardupilot>/Tools/autotest/default_params/copter.parm \
  --add-param-file=<share>/params/x500_ardupilot.params -w
```

- `--model JSON` is the interface the model's `ArduPilotPlugin` speaks.
  Without it ArduPilot flies a quad of its own and ignores Gazebo.
- The two files are loaded in that order, and the last one wins.
- `-l` is where the worlds here are, and the way the quad faces: east.
- `-w` starts from the files, not from what the last run saved.

`ardupilot_sitl.py` has options of its own:

- `--instance N` is for a second vehicle.
- `--params FILE` uses another parameters file in place of the packaged one.
- `--home LAT,LON,ALT,HEADING` starts at another place on the Earth.

`--help` lists every option, as declared in [`ardupilot_sitl.py`](https://github.com/HonuRobotics/holybro_models/blob/lyrical/x500_gazebo/scripts/ardupilot_sitl.py).

Anything else goes to `sim_vehicle.py` as it is: `--console`, `--map`,
`--no-mavproxy`.

### What `px4_sitl.py` does

It starts PX4's own program, told to attach to a model in a running Gazebo
and not to start one:

```bash
ros2 run x500_gazebo px4_sitl.py
```

- `--world` and `--name` say which model to attach to, when it is not `x500` in the world `x500_px4`.
- `--instance` is for a second vehicle.
- `--param NAME=VALUE` sets one more parameter, over the parameters file.
- `--daemon` starts it with no prompt; send commands with `$PX4_DIR/build/px4_sitl_default/bin/px4-commander` and the other `px4-*` programs. PX4 still runs in the foreground of its shell: add `&` to have the shell back.

`--help` lists every option, as declared in [`px4_sitl.py`](https://github.com/HonuRobotics/holybro_models/blob/lyrical/x500_gazebo/scripts/px4_sitl.py).

The airframe is PX4's own simulated X500 (`4001_gz_x500`). What this model
needs different is in `x500_gazebo/params/x500_px4.params`: where its
rotors are, and two settings so the first flight needs no ground station
and no remote control.

It also gives PX4 `GZ_IP=127.0.0.1`, unless `GZ_IP` is already set: Gazebo
is on this computer. On a computer with several network interfaces, Docker's
bridges for one, Gazebo's transport otherwise has several to choose from,
and PX4 misses one sensor or another and never arms. With Gazebo on another
computer, set `GZ_IP` yourself in both, each to its own address on the
network they share; yours is kept.
