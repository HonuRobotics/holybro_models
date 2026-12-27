# Reference

## Config schema

The vehicle config is one YAML document with these top level keys:

| Key | Required | Meaning |
|---|---|---|
| `base` | yes | the root part everything hangs off |
| `topic_namespace` | no (`x500`) | prefix of every part topic: `/<ns>/<name>/...` |
| `parts` | no (`[]`) | the parts to fit: slot entries and free placements |
| `slots` | no | extra mount points the parts do not declare themselves |
| `extra_bridge_topics` | no | appended verbatim to the generated bridge config |

`base` takes `type` (required), `name` (default `base_link`) and
`collision` (default true).

### Fitting a part

Entries under `parts:` come in two shapes. A **slot entry** drops a part
into a slot some part already declares; a **free placement** has no
`slot:` key and bolts the part to a parent at a pose you give.

| Key | Slot entry | Free placement |
|---|---|---|
| `slot` | the slot to fill | - |
| `of` | instance carrying the slot (default `base_link`) | - |
| `parent` | - | link to attach to (default the base) |
| `type` | an accepted type, or `none` to leave empty | required |
| `name` | default: the slot name | required |
| `xyz`, `rpy` | offset from the slot pose | `xyz` required, `rpy` optional |
| `joint`, `axis`, `collision` | optional | optional |
| `topic`, `gz_topic`, `ros_topic`, `bridge` | parts with topics only | parts with topics only |

Instance names must be unique across the vehicle.

```{warning}
The instance key is `of:`, not `on:`. YAML reads a bare `on` as the
boolean `true`, so the entry silently means something else.
```

### Ad hoc slots

Entries under `slots:` add a mount point that no part declares, then fill
it like any other: `of` (instance, default `base_link`), `name`, `xyz`,
`rpy`, `accepts`, `default`, `joint`, `collision`.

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

| Option | For |
|---|---|
| `--instance N` | a second vehicle: ArduPilot's ports move by 10 for each |
| `--params FILE` | another parameters file in place of the packaged one |
| `--home LAT,LON,ALT,HEADING` | another place on the Earth |
| `--keep-params` | leave out `-w` |
| `--ardupilot-dir DIR` | an ArduPilot checkout other than `$ARDUPILOT_DIR` |

Anything else goes to `sim_vehicle.py` as it is: `--console`, `--map`,
`--no-mavproxy`.

### What `px4_sitl.py` does

It starts PX4's own program, told to attach to a model in a running Gazebo
and not to start one:

| | |
|---|---|
| `--world` | the world the model is in, by name or SDF file; `x500_px4` by default |
| `--name` | the model; `x500` by default |
| `--instance` | PX4's instance number, one per vehicle |
| `--params` | the parameters file; this package's by default |
| `--param NAME=VALUE` | one more parameter, over the file; may be repeated |
| `--px4-dir` | the PX4 checkout; `$PX4_DIR` by default |
| `--daemon` | no prompt; send commands with `$PX4_DIR/build/px4_sitl_default/bin/px4-commander` and the other `px4-*` programs. PX4 still runs in the foreground of its shell: add `&` to have the shell back |
| `--print-env` | print the environment PX4 would get, and stop |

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
