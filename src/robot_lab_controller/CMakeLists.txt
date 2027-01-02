cmake_minimum_required(VERSION 3.5)
project(robot_lab_controller)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)

add_library(parallel_steering_critic SHARED src/parallel_steering_critic.cpp)
ament_target_dependencies(parallel_steering_critic dwb_core dwb_msgs pluginlib)
pluginlib_export_plugin_description_file(dwb_core parallel_steering_plugin.xml)
install(TARGETS parallel_steering_critic LIBRARY DESTINATION lib)

add_library(goal_latching_rpp SHARED src/goal_latching_rpp.cpp src/goal_latching_controller.cpp)
target_include_directories(goal_latching_rpp PRIVATE include)
ament_target_dependencies(goal_latching_rpp nav2_core nav2_util
  nav2_regulated_pure_pursuit_controller pluginlib tf2)
pluginlib_export_plugin_description_file(nav2_core goal_latching_rpp_plugin.xml)
install(TARGETS goal_latching_rpp LIBRARY DESTINATION lib)

add_library(any_pose_planner SHARED src/any_pose_planner.cpp)
target_include_directories(any_pose_planner PRIVATE include)
ament_target_dependencies(any_pose_planner nav2_core nav2_costmap_2d nav2_util pluginlib tf2)
pluginlib_export_plugin_description_file(nav2_core any_pose_planner_plugin.xml)
install(TARGETS any_pose_planner LIBRARY DESTINATION lib)

add_library(closest_approach_goal_checker SHARED src/closest_approach_goal_checker.cpp)
target_include_directories(closest_approach_goal_checker PRIVATE include)
ament_target_dependencies(closest_approach_goal_checker nav2_core nav2_costmap_2d nav2_util pluginlib)
pluginlib_export_plugin_description_file(nav2_core closest_approach_goal_checker_plugin.xml)
install(TARGETS closest_approach_goal_checker LIBRARY DESTINATION lib)

include_directories(include)
include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(simple_controller src/simple_controller.cpp)
ament_target_dependencies(simple_controller rclcpp geometry_msgs std_msgs sensor_msgs nav_msgs tf2_ros tf2 ${Eigen_LIBRARIES})

add_executable(noisy_controller src/noisy_controller.cpp)
ament_target_dependencies(noisy_controller rclcpp geometry_msgs sensor_msgs nav_msgs tf2_ros tf2)

add_executable(twist_relay src/twist_relay.cpp)
ament_target_dependencies(twist_relay rclcpp geometry_msgs)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY include
  DESTINATION include
)

install(TARGETS
  simple_controller
  noisy_controller
  twist_relay
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/ackermann_controller.py
  ${PROJECT_NAME}/holonomic_controller.py
  ${PROJECT_NAME}/cleaning_controller.py
  ${PROJECT_NAME}/mapping_controller.py
  ${PROJECT_NAME}/manual_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(parallel_steering_critic_test test/test_parallel_steering_critic.cpp)
  ament_target_dependencies(parallel_steering_critic_test dwb_core dwb_msgs pluginlib)
  ament_add_gtest(goal_latch_test test/test_goal_latch.cpp)
  target_include_directories(goal_latch_test PRIVATE include)
  ament_add_gtest(goal_poses_test test/test_goal_poses.cpp)
  target_include_directories(goal_poses_test PRIVATE include)
  ament_add_gtest(closest_approach_test test/test_closest_approach.cpp)
  target_include_directories(closest_approach_test PRIVATE include)
  ament_add_gtest(sidestep_test test/test_sidestep.cpp)
  target_include_directories(sidestep_test PRIVATE include)
  ament_add_gtest(goal_hold_test test/test_goal_hold.cpp)
  target_include_directories(goal_hold_test PRIVATE include)
  # This host's user site carries an anyio pytest plugin that needs a newer
  # pytest than Humble's, so `python3 -m pytest --version` failed and ament
  # silently registered none of these tests.  None of them uses an
  # autoloaded plugin, so autoload is off for the check and for each run.
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} 1)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(map_saver test/test_map_saver.py TIMEOUT 60 ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
endif()

ament_package()
