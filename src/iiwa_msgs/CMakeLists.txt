cmake_minimum_required(VERSION 3.8)
project(iiwa_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SimulationStatus.msg"
  "msg/MotionStatus.msg"
  "msg/MotionTask.msg"
  "msg/PlanRecord.msg"
  "msg/MotionGoal.msg"
  "msg/MotionRequest.msg"
  "msg/ServoCommand.msg"
  "msg/StopFeedback.msg"
  "msg/TrajectoryWaypoint.msg"
  "msg/TrajectoryRecord.msg"
  "msg/NamedPoseRecord.msg"
  "msg/MotionFault.msg"
  "msg/MotionTraceInfo.msg"
  "msg/SceneObject.msg"
  "msg/SceneSnapshot.msg"
  "msg/PlannerInfo.msg"
  "msg/PlannerRegistry.msg"
  "msg/PilzSegment.msg"
  "msg/PlanningGoal.msg"
  "msg/PlanRequest.msg"
  "msg/PlanCandidate.msg"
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
  "srv/GetPlannerRegistry.srv"
  "srv/PlanMotion.srv"
  "srv/PlanParallel.srv"
  "srv/PlanSequence.srv"
  "srv/ComputeFK.srv"
  "srv/SolveIK.srv"
  "srv/ComputeJacobian.srv"
  "srv/GetFrameTransform.srv"
  "srv/CheckRobotState.srv"
  "srv/SmoothTrajectory.srv"
  "srv/GetScene.srv"
  "srv/MoveToPose.srv"
  "srv/MoveToNamedPose.srv"
  "srv/GetMotionStatus.srv"
  "srv/ControlMotion.srv"
  "srv/SubmitMotion.srv"
  "srv/ManagePlan.srv"
  "srv/ListMotionTasks.srv"
  "srv/StartServo.srv"
  "srv/GetSceneSnapshot.srv"
  "srv/PlanBraking.srv"
  "srv/RequestSafetyStop.srv"
  "srv/GetMotionTrace.srv"
  "srv/ListTrajectories.srv"
  "srv/GetTrajectory.srv"
  "srv/ImportTrajectory.srv"
  "srv/ExportTrajectory.srv"
  "srv/DeleteTrajectory.srv"
  "srv/TransformTrajectory.srv"
  "srv/AuthorizeTrajectory.srv"
  "srv/ExecuteTrajectory.srv"
  "srv/ManageNamedPose.srv"
  "srv/ValidateTrajectory.srv"
  "srv/RetimeTrajectory.srv"
  "action/MoveToPose.action"
  "action/MoveToJoints.action"
  "action/PlanMotion.action"
  "action/ExecuteMotion.action"
  DEPENDENCIES geometry_msgs std_msgs action_msgs moveit_msgs builtin_interfaces control_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
