cmake_minimum_required(VERSION 3.14)
project(x500_gazebo)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)
find_package(x500_description REQUIRED)
find_package(holybro_parts REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# For the one compiled target, the motor command bridge of the ArduPilot
# variant.
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The motor command bridge: joins the one number per motor that
# ArduPilotPlugin publishes into the one command the motor models take.
# Only the ArduPilot variant of the model loads it.
add_library(x500-motor-command-bridge-system SHARED
  src/motor_command_bridge.cpp)
target_link_libraries(x500-motor-command-bridge-system PRIVATE
  gz-sim::core
  gz-plugin::register
  gz-transport::core
  gz-msgs::core)
install(TARGETS x500-motor-command-bridge-system
  LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# Put this package's models dir on GZ_SIM_RESOURCE_PATH so model://x500
# (the composed model, installed under share/x500_gazebo/models/x500)
# resolves in Gazebo. The model is deliberately NOT named after the package:
# Gazebo tries model:// names relative to the current directory first, and a
# source checkout has a directory called x500_gazebo.
ament_environment_hooks("hooks/resource_paths.dsv.in")
ament_environment_hooks("hooks/resource_paths.sh.in")
# And its lib dir on GZ_SIM_SYSTEM_PLUGIN_PATH, for the motor command bridge.
ament_environment_hooks("hooks/plugin_path.dsv.in")
ament_environment_hooks("hooks/plugin_path.sh.in")

install(DIRECTORY
  launch
  worlds
  params
  missions
  DESTINATION share/${PROJECT_NAME})

# ros_gz bridge config is GENERATED from the vehicle config plus the
# assembled URDF (whose <assembly_part> manifest lists the resolved parts,
# defaults included), so bridge topics always match the fitted parts.
# Re-runs when the config, the URDF or the generator changes.
set(vehicle_config ${x500_description_DIR}/../config/x500.yaml)
set(desc_urdf ${x500_description_DIR}/../urdf/x500.urdf)
set(bridge_yaml ${CMAKE_CURRENT_BINARY_DIR}/ros_gz_bridge.yaml)
add_custom_command(
  OUTPUT ${bridge_yaml}
  COMMAND Python3::Interpreter
          ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_bridge_config.py
          ${vehicle_config} ${desc_urdf} ${bridge_yaml}
  DEPENDS ${vehicle_config} ${desc_urdf}
          ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_bridge_config.py
  COMMENT "Generating ros_gz_bridge.yaml from x500.yaml and x500.urdf")
add_custom_target(${PROJECT_NAME}_bridge_yaml ALL DEPENDS ${bridge_yaml})
install(FILES ${bridge_yaml} DESTINATION share/${PROJECT_NAME}/config)

# The URDF the model merges, installed next to it so model://x500/x500.urdf
# resolves. It is the description expanded again with gltf_up:=z: the parts'
# visuals are glTF, which RViz rotates onto ROS axes as it loads and Gazebo
# does not, so Gazebo's copy carries the whole rotation in each visual (see
# part_visual in holybro_parts/urdf/parts.xacro). Everything else is
# identical to the installed description.
set(gz_urdf ${CMAKE_CURRENT_BINARY_DIR}/x500.urdf)
add_custom_command(
  OUTPUT ${gz_urdf}
  COMMAND xacro ${x500_description_DIR}/../urdf/x500.urdf.xacro
          config_file:=${vehicle_config} gltf_up:=z -o ${gz_urdf}
  DEPENDS ${vehicle_config} ${desc_urdf}
  COMMENT "Expanding the Gazebo flavoured x500.urdf (gltf_up:=z)")
add_custom_target(${PROJECT_NAME}_gz_urdf ALL DEPENDS ${gz_urdf})
install(FILES ${gz_urdf} DESTINATION share/${PROJECT_NAME}/models/x500)

# Composed simulation model. model.sdf is GENERATED from model.sdf.xacro at
# build time (reads x500_description/config/x500.yaml, adds the Gazebo
# plugins) and installed as models/x500/model.sdf next to the static
# model.config, i.e. model://x500. The config dependency is EXPLICIT: the
# configure time xacro --deps snapshot cannot resolve $(find) and fails with
# only a warning, leaving the rule without deps.
xacro_add_files(model.sdf.xacro DEPENDS ${vehicle_config} ${desc_urdf}
  INSTALL DESTINATION models/x500)
install(FILES model.config DESTINATION share/${PROJECT_NAME}/models/x500)

# The PX4 flavoured model: the SAME model.sdf.xacro expanded with px4:=true,
# which adds the flight sensors again on the topics PX4 subscribes to. Those
# topics carry the world's name and the instance's, so this copy is for the
# world x500_px4 and the name x500; configure_vehicle.py --px4 --world
# generates one for any other. A second model rather than a wrapper because
# <include merge="true"> does not nest and the composed model already merge
# includes its URDF, which it takes from model://x500.
set(px4_sdf ${CMAKE_CURRENT_BINARY_DIR}/px4/model.sdf)
add_custom_command(
  OUTPUT ${px4_sdf}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/px4
  COMMAND xacro ${CMAKE_CURRENT_SOURCE_DIR}/model.sdf.xacro
          config_file:=${vehicle_config} px4:=true px4_world:=x500_px4
          -o ${px4_sdf}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/model.sdf.xacro ${vehicle_config}
          ${desc_urdf}
  COMMENT "Expanding model.sdf.xacro with px4:=true")
add_custom_target(${PROJECT_NAME}_px4_model ALL DEPENDS ${px4_sdf})
install(FILES ${px4_sdf} models/x500_with_px4/model.config
  DESTINATION share/${PROJECT_NAME}/models/x500_with_px4)

# The ArduPilot flavoured model: the same source expanded with
# ardupilot:=true, which adds the autopilot's IMU, the ArduPilotPlugin and
# the motor command bridge. It carries no world name, so this one copy
# serves any world; configure_vehicle.py --ardupilot generates one for
# another loadout or name.
set(ardupilot_sdf ${CMAKE_CURRENT_BINARY_DIR}/ardupilot/model.sdf)
add_custom_command(
  OUTPUT ${ardupilot_sdf}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/ardupilot
  COMMAND xacro ${CMAKE_CURRENT_SOURCE_DIR}/model.sdf.xacro
          config_file:=${vehicle_config} ardupilot:=true
          -o ${ardupilot_sdf}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/model.sdf.xacro ${vehicle_config}
          ${desc_urdf}
  COMMENT "Expanding model.sdf.xacro with ardupilot:=true")
add_custom_target(${PROJECT_NAME}_ardupilot_model ALL DEPENDS ${ardupilot_sdf})
install(FILES ${ardupilot_sdf} models/x500_with_ardupilot/model.config
  DESTINATION share/${PROJECT_NAME}/models/x500_with_ardupilot)
install(FILES model.sdf.xacro DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/generate_bridge_config.py
  scripts/configure_vehicle.py
  scripts/px4_sitl.py
  scripts/px4_mission.py
  scripts/ardupilot_sitl.py
  scripts/ardupilot_mission.py
  DESTINATION lib/${PROJECT_NAME})
# Not tools: the ones above import them from beside them.
install(FILES scripts/x500_names.py scripts/mavlink_mission.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bridge_generator test/test_bridge_generator.py
    TIMEOUT 60)
  ament_add_pytest_test(test_configure_vehicle test/test_configure_vehicle.py
    TIMEOUT 300)
  ament_add_pytest_test(test_model_generation test/test_model_generation.py
    TIMEOUT 180)
  # NOCAPTURE so the sim output printed at teardown reaches the test logs
  # even when every assertion passes.
  ament_add_pytest_test(test_gz_launch test/test_gz_launch.py TIMEOUT 420
    NOCAPTURE)
  ament_add_pytest_test(test_ros_launch test/test_ros_launch.py TIMEOUT 300
    NOCAPTURE)
  # PX4 SITL: what PX4 needs from this package, checked with no PX4 around.
  ament_add_pytest_test(test_px4_params test/test_px4_params.py TIMEOUT 120)
  ament_add_pytest_test(test_px4_mission test/test_px4_mission.py TIMEOUT 120)
  ament_add_pytest_test(test_px4_mission_link test/test_px4_mission_link.py TIMEOUT 120)
  ament_add_pytest_test(test_gz_px4_world test/test_gz_px4_world.py TIMEOUT 420
    NOCAPTURE)
  # ArduPilot SITL: what ArduCopter needs from this package, checked with no
  # ArduPilot around.
  ament_add_pytest_test(test_ardupilot_params test/test_ardupilot_params.py
    TIMEOUT 120)
  ament_add_pytest_test(test_ardupilot_mission test/test_ardupilot_mission.py
    TIMEOUT 120)
  ament_add_pytest_test(test_gz_ardupilot_world test/test_gz_ardupilot_world.py
    TIMEOUT 420 NOCAPTURE)
  ament_add_pytest_test(test_ros_ardupilot_launch test/test_ros_ardupilot_launch.py
    TIMEOUT 300 NOCAPTURE)
endif()

ament_package()
