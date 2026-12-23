cmake_minimum_required(VERSION 3.8)
project(iiwa_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

# Узел-сторож готовности симуляции Gazebo.
install(
  PROGRAMS scripts/simulation_watchdog.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME simulation_watchdog
)

install(
  PROGRAMS scripts/controller_supervisor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME controller_supervisor
)

ament_package()
