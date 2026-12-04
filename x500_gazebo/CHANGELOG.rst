^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package x500_gazebo
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* ArduPilot SITL through the launch: ardupilot:=true and ardupilot_instance:= on sim.launch.xml, which then takes the new vehicle free world x500_ground_1ms.sdf. Several ArduCopter vehicles in one world: ardupilot_instance:= on model.sdf.xacro and configure_vehicle.py --ardupilot --instance, which move the ArduPilotPlugin's port by 10 for each.
* ArduPilot SITL: ardupilot_mission.py flies missions/x500_square.plan, the mission PX4 flies, under ArduCopter. What the two share (reading a plan, the upload, following the flight) is in mavlink_mission.py; px4_mission.py keeps what is PX4's.
* ArduPilot SITL: params/x500_ardupilot.params and ardupilot_sitl.py, which starts ArduCopter, through ArduPilot's sim_vehicle.py, for a model in a running Gazebo.
* An ArduPilot SITL variant of the model: ardupilot:=true on model.sdf.xacro adds an IMU for the autopilot, the ArduPilotPlugin and x500-motor-command-bridge-system, which joins its channels into the motors' command; model://x500_with_ardupilot; the world x500_ardupilot.sdf; configure_vehicle.py --ardupilot. One autopilot a model: with px4:=true it is an error.
* PX4 SITL: a mission, missions/x500_square.plan, and px4_mission.py, which uploads a QGroundControl plan over MAVLink and flies it.
* PX4 SITL: the world x500_px4.sdf, params/x500_px4.params and px4_sitl.py, which starts PX4 on a model in a running Gazebo.
* A PX4 SITL variant of the model: px4:=true on model.sdf.xacro adds the flight sensors again on the topics PX4 reads; model://x500_with_px4; configure_vehicle.py --px4 --world.
* The motor command bus is bridged to ROS as actuator_msgs/msg/Actuators on /<name>/command/motor_speed.
* One name per instance: configure_vehicle.py --name and the launch pose (x y z roll pitch yaw); joint states, topics, overrides and sensor frame ids under the instance name.
* Motors and sensors placed by the assembly resolution; launch time loadouts via configure_vehicle.py; model://x500.
* Initial import: generated composed model (four rotor actuators, flight
  sensors), aerial playground world, sim launch and generated ros_gz bridge.
