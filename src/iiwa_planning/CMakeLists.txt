cmake_minimum_required(VERSION 3.8)
project(iiwa_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(pilz_industrial_motion_planner REQUIRED)
find_package(iiwa_msgs REQUIRED)
find_package(ruckig REQUIRED)

add_executable(motion_planning_cpp src/motion_planning_cpp.cpp)
target_include_directories(motion_planning_cpp PUBLIC include)

ament_target_dependencies(motion_planning_cpp
  rclcpp
  moveit_ros_planning_interface
  moveit_core
  moveit_ros_planning
  moveit_msgs
  geometry_msgs
)

add_executable(planning_native src/planning_native.cpp)
target_include_directories(planning_native PUBLIC include)
ament_target_dependencies(planning_native
  rclcpp
  moveit_ros_planning_interface
  moveit_core
  moveit_ros_planning
  moveit_msgs
  geometry_msgs
  pluginlib
  ament_index_cpp
  pilz_industrial_motion_planner
  iiwa_msgs
)
target_link_libraries(planning_native
  pilz_industrial_motion_planner::command_list_manager
  ruckig::ruckig
)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS
  motion_planning_cpp
  planning_native
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/move_to_pose_server.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME move_to_pose_server
)

install(PROGRAMS
  scripts/motion_sequence_runner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME motion_sequence_runner
)

install(PROGRAMS
  scripts/motion_manager.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME motion_manager
)

install(PROGRAMS
  scripts/motion_domain_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME motion_domain_bridge
)

install(PROGRAMS
  scripts/motion_safety_supervisor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME motion_safety_supervisor
)

install(FILES
  scripts/motion_sequence_config.json
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
