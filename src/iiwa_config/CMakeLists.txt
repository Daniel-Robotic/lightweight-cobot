cmake_minimum_required(VERSION 3.8)
project(iiwa_config)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../cobot-setting.yaml"
  DESTINATION share/${PROJECT_NAME}/config
  RENAME setting.yaml
)

ament_package()
