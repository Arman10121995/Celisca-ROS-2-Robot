cmake_minimum_required(VERSION 3.8)
project(robot_lab_maps)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# The pinned occupancy generator is a Fortress system plugin, independent of
# the active robot backend. Keep data-only builds usable without that SDK.
find_package(ignition-gazebo6 QUIET)
if(ignition-gazebo6_FOUND)
  find_package(ignition-physics5 REQUIRED COMPONENTS sdf heightmap mesh)
  find_package(ignition-common4 REQUIRED COMPONENTS graphics)
  find_package(ignition-plugin1 REQUIRED COMPONENTS register)
  find_package(ignition-transport11 REQUIRED)
  find_package(ignition-msgs8 REQUIRED)
  add_library(robot_lab_gait_physics SHARED vendor/gait_physics/Physics.cc)
  target_compile_features(robot_lab_gait_physics PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_gait_physics ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-physics5::ignition-physics5
    ignition-physics5::sdf ignition-physics5::heightmap ignition-physics5::mesh
    ignition-common4::graphics ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_gait_physics LIBRARY DESTINATION lib)
  install(DIRECTORY vendor/gait_physics/ DESTINATION share/${PROJECT_NAME}/vendor/gait_physics
    FILES_MATCHING PATTERN LICENSE PATTERN provenance.json)
  add_library(robot_lab_2dmap_system SHARED vendor/gazebo_2dmap/gz_2Dmap_system.cc)
  target_compile_features(robot_lab_2dmap_system PRIVATE cxx_std_17)
  target_include_directories(robot_lab_2dmap_system PRIVATE vendor/gazebo_2dmap)
  target_link_libraries(robot_lab_2dmap_system
    ignition-gazebo6::ignition-gazebo6 ignition-plugin1::ignition-plugin1
    ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_2dmap_system LIBRARY DESTINATION lib)
  add_library(robot_lab_command_watchdog SHARED systems/command_watchdog.cc)
  target_compile_features(robot_lab_command_watchdog PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_command_watchdog ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_command_watchdog LIBRARY DESTINATION lib)
  add_library(robot_lab_simulation_seed SHARED systems/simulation_seed.cc)
  target_compile_features(robot_lab_simulation_seed PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_simulation_seed ignition-gazebo6::ignition-gazebo6 ignition-plugin1::ignition-plugin1)
  install(TARGETS robot_lab_simulation_seed LIBRARY DESTINATION lib)
  add_library(robot_lab_actor_colliders SHARED systems/actor_colliders.cc)
  target_compile_features(robot_lab_actor_colliders PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_actor_colliders ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-common4::graphics)
  install(TARGETS robot_lab_actor_colliders LIBRARY DESTINATION lib)
  add_library(robot_lab_force_pulse SHARED systems/force_pulse.cc)
  target_compile_features(robot_lab_force_pulse PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_force_pulse ignition-gazebo6::ignition-gazebo6 ignition-plugin1::ignition-plugin1)
  install(TARGETS robot_lab_force_pulse LIBRARY DESTINATION lib)
  add_library(robot_lab_coupled_joints SHARED systems/coupled_joints.cc)
  target_compile_features(robot_lab_coupled_joints PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_coupled_joints ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_coupled_joints LIBRARY DESTINATION lib)
  add_library(robot_lab_amphibious_drive SHARED systems/amphibious_drive.cc)
  target_compile_features(robot_lab_amphibious_drive PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_amphibious_drive ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_amphibious_drive LIBRARY DESTINATION lib)
  add_library(robot_lab_gait_contacts SHARED systems/gait_contact_frame.cc)
  target_compile_features(robot_lab_gait_contacts PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_gait_contacts ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_gait_contacts LIBRARY DESTINATION lib)
  add_library(robot_lab_tracked_vehicle SHARED vendor/native_tracks/TrackedVehicle.cc)
  target_compile_features(robot_lab_tracked_vehicle PRIVATE cxx_std_17)
  target_link_libraries(robot_lab_tracked_vehicle ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1 ignition-transport11::ignition-transport11 ignition-msgs8::ignition-msgs8)
  install(TARGETS robot_lab_tracked_vehicle LIBRARY DESTINATION lib)
endif()
install(DIRECTORY vendor/native_tracks/ DESTINATION share/${PROJECT_NAME}/vendor/native_tracks)
install(DIRECTORY vendor/gazebo_2dmap/ DESTINATION share/${PROJECT_NAME}/vendor/gazebo_2dmap)
install(PROGRAMS tools/generate_occupancy_map.py DESTINATION lib/${PROJECT_NAME})

# Install all map data under share/maps/maps/<map_name>/...
install(
  DIRECTORY maps/
  DESTINATION share/${PROJECT_NAME}/maps
)

# Install P4.6 navigation/seed metadata under share/maps/config/...
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install the world generators/validators so they can be re-run from an install.
install(
  DIRECTORY tools/
  DESTINATION share/${PROJECT_NAME}/tools
)

# Install MJCF (MuJoCo) world files under share/maps/mjcf/...
install(
  DIRECTORY mjcf/
  DESTINATION share/${PROJECT_NAME}/mjcf
)

if(BUILD_TESTING)
  # This host's user site carries an anyio pytest plugin that needs a newer
  # pytest than Humble's, so `python3 -m pytest --version` failed and ament
  # silently registered none of these tests.  None of them uses an
  # autoloaded plugin, so autoload is off for the check and for each run.
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} 1)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(mjcf_worlds test/test_mjcf_worlds.py TIMEOUT 180 ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(arena_clearance test/test_arena_clearance.py TIMEOUT 60 ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(furnish_occupancy_map test/test_furnish_occupancy_map.py TIMEOUT 120 ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
endif()

ament_package()
