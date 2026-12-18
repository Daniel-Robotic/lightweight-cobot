cmake_minimum_required(VERSION 3.8)
project(iiwa_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SimulationStatus.msg"
  "msg/SceneObject.msg"
  "msg/SceneSnapshot.msg"
  "srv/GetSimulationStatus.srv"
  "srv/ControlSimulation.srv"
  "srv/ControlCamera.srv"
  "srv/CreateSceneObject.srv"
  "srv/UpdateSceneObject.srv"
  "srv/DeleteSceneObject.srv"
  "srv/AttachObject.srv"
  "srv/DetachObject.srv"
  "srv/CheckCollision.srv"
  "srv/ValidatePlan.srv"
  "srv/GetScene.srv"
  "srv/MoveToPose.srv"
  "srv/MoveToNamedPose.srv"
  "action/MoveToPose.action"
  "action/MoveToJoints.action"
  DEPENDENCIES geometry_msgs std_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
