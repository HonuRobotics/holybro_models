# Holybro models

ROS 2 / Gazebo Sim model packages for Holybro vehicles: currently the X500
V2 quadcopter development kit, built from a configurable part library.
Targets **ROS 2 Lyrical + Gazebo Jetty** (the default pairing on Ubuntu
26.04), via `ros_gz`.

**Documentation: <https://honurobotics.github.io/holybro_models/>**

The site covers running and configuring the X500, the ROS interfaces and
the design of the parts pipeline. Setup and the autopilot tutorials are in
the [gz-maritime docs](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/index.html).

## Quick start

```bash
mkdir -p ~/maritime_ws/src
cd ~/maritime_ws/src && git clone https://github.com/HonuRobotics/holybro_models.git
cd ~/maritime_ws
rosdep update
rosdep install --from-paths src --ignore-packages-from-source --default-yes
colcon build --merge-install
source install/setup.bash
ros2 launch x500_gazebo sim.launch.xml
```

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). Licensed Apache 2.0 (see
[LICENSE](LICENSE)). The visual models' provenance is in [NOTICE](NOTICE) and
`holybro_parts/models/README.md`.
