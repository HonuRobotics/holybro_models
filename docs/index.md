# Holybro Models

Simulation models of [Holybro](https://holybro.com) vehicles for ROS 2 and Gazebo, starting with the X500 quadcopter.

```{figure} img/x500-studio.jpg
:alt: The X500 model
:width: 60%
:target: vehicles/x500/index.html

X500 (UAV)
```

## Where to start

- Setup:
    - [gz-maritime, Tutorials](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/index.html) to set up the companion `gz-maritime` environment.
    - [gz-maritime, Autopilots](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/index.html): the X500 flying with PX4 or ArduPilot.
- Run the X500: [Running the simulation](vehicles/x500/running.md).
- [Vehicles](vehicles/index.md): the X500 manual, with launch arguments, topics and configuration.
- [How-to guides](how-to/index.md): change the loadout, generate the artifacts yourself, add a part.
- [Reference](reference/index.md): the config schema, the parts catalog, topics, packages and starter scripts.
- [Design](design/index.md): how the model is built and why, and the SITL specs.
- [Contributing](contributing/index.md)

```{toctree}
:hidden:
:maxdepth: 4

Home <self>
Vehicles <vehicles/index>
How-to guides: goals <how-to/index>
Reference: information <reference/index>
Design <design/index>
Contributing <contributing/index>
```

```{toctree}
:hidden:
:caption: Companion docs

gz-maritime <https://honurobotics.github.io/gz-maritime/lyrical/>
bluerobotics_models <https://honurobotics.github.io/bluerobotics_models/lyrical/>
```
