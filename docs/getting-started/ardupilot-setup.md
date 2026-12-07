# Set up ArduPilot SITL

Optional. The X500 simulates and takes motor commands from ROS 2 without
an autopilot; this page adds [ArduPilot](https://ardupilot.org), built for
the PC ("software in the loop", SITL), so the simulated X500 can be armed,
flown and sent on missions under ArduCopter.

The X500 also flies under PX4. The two are set up apart and do not get in
each other's way: see [PX4 or ArduPilot](autopilots.md).

```{note}
Tried on Ubuntu 26.04 with ROS 2 Lyrical and its Gazebo (Jetty), on the
computer itself, not inside the
[drydock](https://github.com/HonuRobotics/drydock) container. The steps are
those of `bluerobotics_models`, which sets up the same ArduPilot for the
BlueBoat and the BlueROV2: one installation serves the three vehicles.
```

## Prerequisites

[Install the models](installation.md) into a colcon workspace; `~/ws` below.
Then the system packages ArduPilot is built with:

```bash
sudo apt install build-essential ccache g++ gawk git make wget libtool \
  libxml2-dev libxslt1-dev python3-dev python3-pip python3-venv \
  python3-setuptools python3-numpy python3-pyparsing python3-psutil \
  python3-pexpect
```

ArduPilot's own installer is not used here: see
[Why not ArduPilot's installer](#why-not-ardupilots-installer).

## What gets installed

| Piece | What it is | How | Where |
|---|---|---|---|
| ArduPilot | the flight code, built as a PC program, `arducopter`, and `sim_vehicle.py`, which starts it | source, `waf` | `~/ws/thirdparty/ardupilot` |
| `ardupilot_gazebo` | a Gazebo plugin, `ArduPilotPlugin`, that the model loads and ArduPilot talks to | source, `cmake` | `~/ws/thirdparty/ardupilot_gazebo` |
| A Python environment | MAVProxy, ArduPilot's command line ground station, and what it needs | `venv` and `pip` | inside the ArduPilot checkout |
| QGroundControl | a ground station with a map | AppImage download | anywhere; optional |

Unlike PX4, something is added to Gazebo: the plugin. This repository adds
the rest, a variant of the model that loads it.

## Get the sources

ArduPilot is pinned to the release `Copter-4.7.1`, and the plugin to one
commit:

```bash
mkdir -p ~/ws/thirdparty
cd ~/ws/thirdparty
git clone https://github.com/ArduPilot/ardupilot.git
git -C ardupilot checkout Copter-4.7.1
git -C ardupilot submodule update --init --recursive

git clone https://github.com/ArduPilot/ardupilot_gazebo.git
git -C ardupilot_gazebo checkout f116b03552d05c8d0b0bed5ed67033a1183121d1
```

`Copter-4.7.1` and `Rover-4.7.1` are the same commit: a checkout made for
the BlueBoat is the right one already.

## Build the plugin

```bash
source /opt/ros/lyrical/setup.bash
cd ~/ws/thirdparty/ardupilot_gazebo
export GZ_VERSION=jetty
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j$(nproc)
```

`GZ_VERSION=jetty` is needed: without it the plugin looks for an older
Gazebo. It leaves `build/libArduPilotPlugin.so`.

## Build ArduCopter

MAVProxy is not an Ubuntu package and Ubuntu's own Python takes nothing
from `pip`, so it goes in an environment of its own, which sees the system's
packages too:

```bash
cd ~/ws/thirdparty/ardupilot
python3 -m venv --system-site-packages venv-ardupilot
source venv-ardupilot/bin/activate
pip install MAVProxy future

./waf configure --board sitl
./waf copter
```

It leaves `build/sitl/bin/arducopter`.

## Environment

One script to source in every shell that runs ArduPilot or a world with an
ArduPilot model, after the workspace. Save this as
`~/ws/thirdparty/setup-ardupilot.sh`:

```bash
# Source before running gz sim or ArduPilot SITL, after the colcon workspace.
export ARDUPILOT_DIR=$HOME/ws/thirdparty/ardupilot
AP_GZ=$HOME/ws/thirdparty/ardupilot_gazebo

# The environment first: activating it puts PATH back as it was.
[ "$VIRTUAL_ENV" = "$ARDUPILOT_DIR/venv-ardupilot" ] \
  || . "$ARDUPILOT_DIR/venv-ardupilot/bin/activate"

export GZ_VERSION=jetty
export GZ_SIM_SYSTEM_PLUGIN_PATH=$AP_GZ/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
export GZ_SIM_RESOURCE_PATH=$AP_GZ/models:$AP_GZ/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}

case ":$PATH:" in
  *":$ARDUPILOT_DIR/Tools/autotest:"*) ;;
  *) export PATH="$ARDUPILOT_DIR/Tools/autotest:$PATH" ;;
esac
```

and source both:

```bash
source ~/ws/install/setup.bash
source ~/ws/thirdparty/setup-ardupilot.sh
```

`ARDUPILOT_DIR` is where this repository's tools look for ArduPilot.

## Check it

ArduPilot's own quadcopter, the Iris, before ours. Two shells, both with
the two files sourced. In the first:

```bash
gz sim -r iris_runway.sdf
```

In the second:

```bash
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map -w
```

It prints `Using defaults from` and two files, `copter.parm` and
`gazebo-iris.parm`: the frame `gazebo-iris` brings the Iris's parameters.

Wait for `EKF3 IMU0 origin set` in the console, about 25 s, and ten
seconds more. Then at the prompt:

```
mode guided
arm throttle
takeoff 5
```

`arm throttle` answers `ARMED`, and the Iris climbs to 5 m and holds there.
`mode land` brings it down, and it ends with `DISARMED`.

If `arm throttle` answers with a reason instead, such as `Arm: Gyros
inconsistent`, it was too early: wait a few seconds and type it again.

Next: [Fly the X500 with ArduPilot](ardupilot-first-flight.md).

## Troubleshooting

**`Could not find a package configuration file provided by "gz-cmake3"`
building the plugin**: `GZ_VERSION` is not `jetty` in that shell.

**`gstreamer-1.0` not found building the plugin**: its camera plugin needs
GStreamer's development packages, whether or not you use it:
`sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev`.

**`sim_vehicle.py: command not found`**: `setup-ardupilot.sh` is not sourced
in this shell.

**`No such file or directory: 'mavproxy.py'`**, or **`No module named
'future'`**: the environment lacks its packages. With it active,
`pip install MAVProxy future`.

**`E: Unable to locate package python3-argparse`**, or **`error:
externally-managed-environment`**: that is ArduPilot's installer, which
this page does not use. Follow [Prerequisites](#prerequisites) and
[Build ArduCopter](#build-arducopter) instead.

**`No JSON sensor message received, resending servos`, over and over**:
ArduPilot is running and nothing answers it. Gazebo is not running, is
paused, or the model in it has no `ArduPilotPlugin`: check that
`GZ_SIM_SYSTEM_PLUGIN_PATH` has `ardupilot_gazebo/build` in the shell that
started Gazebo.

**`PreArm: Motors: Check frame class and type`**: ArduCopter started
without the Iris's parameters. `-f gazebo-iris` brings them: check that
argument, and that `sim_vehicle.py` printed `Using defaults from` with the
two files.

## Reference

### Why these versions

ArduPilot 4.7.1 is the release `bluerobotics_models` flies the BlueBoat and
the BlueROV2 with. The plugin's commit is the one the X500 was flown with
here; it is later than the one `bluerobotics_models` pins, and the three
vehicles run with it. When a pin moves, this page and
[the spec](../project/ardupilot-sitl-spec.md) move together.

### Why an environment of its own

Ubuntu's Python is managed by the system: `pip install` into it ends with
`externally-managed-environment`, and MAVProxy has no Ubuntu package. The
environment is made with `--system-site-packages`, so ArduPilot's build
finds the system's packages in it as well. `empy` is one of them: it is not
in the list under [Prerequisites](#prerequisites) because ROS installs it.
PX4 has the same need and its own environment. One shell holds one of them,
so run each autopilot in a shell of its own.

### Why not ArduPilot's installer

ArduPilot installs what it needs with
`Tools/environment_install/install-prereqs-ubuntu.sh`. At 4.7.1 it does not
know Ubuntu 26.04: it asks `apt` for `python3-argparse`, which does not
exist, and stops there. Past that, its `pip` step would go to the system's
Python, which Ubuntu refuses. So this page does its two steps by hand: the
packages under [Prerequisites](#prerequisites) are taken from the
installer's list, and `pip install MAVProxy future` is all of its Python
list that the build and the check above need.
