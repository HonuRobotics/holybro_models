# x500_gazebo

Gazebo Sim bring up for the Holybro X500: the composed simulation model
(one motor per propeller part, flight sensors), worlds, the sim launch with
launch time loadouts and the generated ros_gz bridge. For PX4 in
simulation: a variant of the model PX4 can read, its world, the parameters
and `px4_sitl.py`, which starts PX4 on it. For ArduPilot in simulation: a
variant of the model with ArduPilot's plugin, a bridge from its channels to
the motors (the one compiled target here), its world, the parameters and
`ardupilot_sitl.py`, which starts ArduCopter on it.

Documentation: https://honurobotics.github.io/holybro_models/
