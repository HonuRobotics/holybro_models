# Running the simulation

```bash
ros2 launch x500_gazebo sim.launch.xml
```

Launches the vehicle in its default configuration: every artifact of the
loadout is generated at start (URDF, composed model, bridge config, into
a directory under `$ROS_HOME`), the model is spawned as `x500` into the
ground world and the ROS bridge comes up with it. The vehicle rests on
its landing gear; the rotors idle until something publishes on the motor
bus ([Actuators](actuators.md)).

![](../../img/x500.png)

To run a custom vehicle instead, pass a loadout file with `config_file:=`;
the [configuration page](configuration.md) describes the slots and
[Change the loadout](../../how-to/index.md) walks through writing one.

To see every argument with its default and what it does:

```bash
ros2 launch x500_gazebo sim.launch.xml --show-args
```

They are declared in [`sim.launch.xml`](https://github.com/HonuRobotics/holybro_models/blob/lyrical/x500_gazebo/launch/sim.launch.xml). The most used:

- `config_file`: the vehicle loadout, expanded at launch.
- `name`: the instance name, which is the Gazebo model name, the topic namespace (`/<name>/...`) and the TF prefix. See [Run several instances](https://honurobotics.github.io/gz-maritime/lyrical/how-to/several-vehicles.html#names-and-overrides).
- `x`, `y`, `z`, `roll`, `pitch`, `yaw`: where the vehicle is spawned. By default it drops onto the landing gear.
- `world`: the world it is spawned into.
- `gui`: `gui:=false` runs without the Gazebo window.
- `rviz`: `rviz:=true` starts RViz on the instance's frames.
- `ardupilot`: `ardupilot:=true` spawns the variant ArduPilot can fly, in a world with the time step it needs ([ArduPilot with the launch](https://honurobotics.github.io/gz-maritime/lyrical/how-to/autopilot/ardupilot-launch.html)).

## Choosing the world

By default the vehicle is spawned into the vehicle free ground world
(`x500_ground.sdf`). The `world:=` argument swaps the environment without
changing anything else about the simulation: pass any vehicle free world
SDF:

```bash
ros2 launch x500_gazebo sim.launch.xml world:=/path/my_world.sdf
# for example
ros2 launch x500_gazebo sim.launch.xml world:="$(ros2 pkg prefix --share x500_gazebo)/worlds/x500_playground.sdf"
```

## In RViz

To watch the simulation in RViz, ask the sim launch for it:

```bash
ros2 launch x500_gazebo sim.launch.xml rviz:=true
```

The frames carry the instance name (`<name>/base_link`), so this RViz has
its fixed frame and its RobotModel TF prefix set to the instance.

To see the model in RViz without Gazebo, with sliders to spin the rotors:

```bash
ros2 launch x500_description display.launch.xml
```

This launch stands alone: it runs a state publisher of its own, so do not
run it next to `sim.launch.xml`.

![](../../img/rviz.png)
