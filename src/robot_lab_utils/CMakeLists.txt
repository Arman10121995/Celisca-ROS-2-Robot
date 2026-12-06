cmake_minimum_required(VERSION 3.8)
project(robot_lab_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(twist_mux_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(safety_stop src/safety_stop.cpp)
ament_target_dependencies(safety_stop rclcpp std_msgs sensor_msgs geometry_msgs twist_mux_msgs rclcpp_action visualization_msgs)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS
  safety_stop
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/safety_stop.py
  ${PROJECT_NAME}/fleet_controller.py
  ${PROJECT_NAME}/fleet_rmf_adapter.py
  ${PROJECT_NAME}/fleet_infrastructure.py
  ${PROJECT_NAME}/marine_controller.py
  ${PROJECT_NAME}/marine_mujoco_plant.py
  ${PROJECT_NAME}/marine_pybullet_plant.py
  ${PROJECT_NAME}/marine_tethys_plant.py
  ${PROJECT_NAME}/marine_isaac_plant.py
  ${PROJECT_NAME}/car_parking.py
  ${PROJECT_NAME}/sensor_fault_relay.py
  ${PROJECT_NAME}/fiducial_object_pose.py
  ${PROJECT_NAME}/rgbd_object_pose.py
  ${PROJECT_NAME}/surface_controller.py
  ${PROJECT_NAME}/amphibious_controller.py
  ${PROJECT_NAME}/auv_controller.py
  ${PROJECT_NAME}/marine_sensors.py
  ${PROJECT_NAME}/marine_navigation.py
  ${PROJECT_NAME}/marine_camera_relay.py
  ${PROJECT_NAME}/tracked_control.py
  ${PROJECT_NAME}/gait_controller.py
  ${PROJECT_NAME}/gait_odometry.py
  ${PROJECT_NAME}/serpentine_odometry.py
  ${PROJECT_NAME}/gait_initial_pose.py
  ${PROJECT_NAME}/gait_sensor_relay.py
  ${PROJECT_NAME}/gait_gazebo_adapter.py
  ${PROJECT_NAME}/map_archive.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES ${PROJECT_NAME}/vendor/HEXAPOD_LICENSE DESTINATION share/${PROJECT_NAME}/licenses)
install(FILES ${PROJECT_NAME}/_vendor/PythonRobotics.LICENSE
  ${PROJECT_NAME}/_vendor/pythonrobotics-provenance.json DESTINATION share/${PROJECT_NAME}/licenses)


ament_package()
