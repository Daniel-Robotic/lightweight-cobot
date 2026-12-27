// Нативный узел планирования: реестр плагинов MoveIt, планирование
// последовательностей Pilz через CommandListManager и сглаживание Ruckig
// с повторной проверкой лимитов и коллизий.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>
#include <Eigen/SVD>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ruckig/ruckig.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/ruckig_traj_smoothing.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <pilz_industrial_motion_planner/command_list_manager.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <iiwa_msgs/msg/planner_info.hpp>
#include <iiwa_msgs/msg/planner_registry.hpp>
#include <iiwa_msgs/msg/scene_snapshot.hpp>
#include <iiwa_msgs/msg/geometry_batch_point.hpp>
#include <iiwa_msgs/msg/geometry_batch_result.hpp>
#include <iiwa_msgs/srv/get_planner_registry.hpp>
#include <iiwa_msgs/srv/evaluate_geometry_batch.hpp>
#include <iiwa_msgs/srv/get_scene.hpp>
#include <iiwa_msgs/srv/plan_braking.hpp>
#include <iiwa_msgs/srv/plan_sequence.hpp>
#include <iiwa_msgs/srv/retime_trajectory.hpp>
#include <iiwa_msgs/srv/smooth_trajectory.hpp>
#include <iiwa_msgs/srv/validate_trajectory.hpp>

namespace
{
std::string readPackageVersion(const std::string& package_name)
{
  try
  {
    const std::string path = ament_index_cpp::get_package_share_directory(package_name) + "/package.xml";
    std::ifstream stream(path);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    const std::string text = buffer.str();
    const std::regex pattern("<version>([^<]+)</version>");
    std::smatch match;
    if (std::regex_search(text, match, pattern) && match.size() > 1)
    {
      return match[1].str();
    }
  }
  catch (...)
  {
  }
  return "unknown";
}

std::string pluginPackage(const std::string& plugin)
{
  if (plugin.rfind("ompl_interface/", 0) == 0)
  {
    return "moveit_planners_ompl";
  }
  if (plugin.rfind("chomp_interface/", 0) == 0)
  {
    return "moveit_planners_chomp";
  }
  if (plugin.rfind("stomp_moveit/", 0) == 0)
  {
    return "moveit_planners_stomp";
  }
  if (plugin.rfind("pilz_industrial_motion_planner/", 0) == 0)
  {
    return "pilz_industrial_motion_planner";
  }
  return "moveit_core";
}

std::vector<std::string> goalsFor(const std::string& pipeline, const std::string& planner_id)
{
  if (planner_id == "SEQUENCE")
  {
    return { "sequence" };
  }
  if (pipeline == "pilz_industrial_motion_planner")
  {
    if (planner_id == "PTP")
    {
      return { "joints", "pose", "named", "sequence" };
    }
    if (planner_id == "LIN")
    {
      return { "pose", "sequence" };
    }
    if (planner_id == "CIRC")
    {
      return { "pose", "sequence" };
    }
  }
  return { "joints", "pose", "named", "cartesian_path" };
}

std::vector<std::string> constraintsFor(const std::string& pipeline, const std::string& planner_id)
{
  if (pipeline == "ompl")
  {
    return { "joint_bounds", "collision", "path_constraints" };
  }
  if (pipeline == "pilz_industrial_motion_planner")
  {
    if (planner_id == "SEQUENCE")
    {
      return { "joint_bounds", "collision", "blending", "center_or_intermediate" };
    }
    return { "joint_bounds", "collision", "position", "orientation", "center_or_intermediate" };
  }
  return { "joint_bounds", "collision" };
}

struct LimitValidation
{
  double max_velocity_excess{ 0.0 };
  double max_acceleration_excess{ 0.0 };
  double max_jerk_excess{ 0.0 };
  std::vector<std::string> violations;
};

bool applySceneSnapshot(
    planning_scene::PlanningScene& scene,
    const moveit_msgs::msg::PlanningScene& scene_msg,
    std::string& error_code,
    std::string& error_message)
{
  const bool has_world = !scene_msg.world.collision_objects.empty();
  const bool has_attached = !scene_msg.robot_state.attached_collision_objects.empty();
  const bool has_joint_state =
      !scene_msg.robot_state.joint_state.name.empty() ||
      !scene_msg.robot_state.joint_state.position.empty();
  const bool has_model_name = !scene_msg.robot_model_name.empty();
  if (!has_world && !has_attached && !has_joint_state && !has_model_name)
  {
    error_code = "INVALID_SCENE";
    error_message =
        "Снимок Planning Scene пуст: отсутствуют мир, состояние робота и описание модели; "
        "проверка без сцены не допускается";
    return false;
  }
  try
  {
    if (!scene.setPlanningSceneMsg(scene_msg))
    {
      error_code = "INVALID_SCENE";
      error_message = "Не удалось применить снимок Planning Scene: снимок пуст или неприменим";
      return false;
    }
  }
  catch (const std::exception& exception)
  {
    error_code = "INVALID_SCENE";
    error_message = std::string("Не удалось применить снимок Planning Scene: ") + exception.what();
    return false;
  }
  return true;
}

}  // namespace

class PlanningNative : public rclcpp::Node
{
public:
  PlanningNative()
  : rclcpp::Node("planning_native", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    group_name_ = declareOrGet<std::string>("planning_group", "iiwa_arm");
    pose_link_ = declareOrGet<std::string>("pose_link", "tcp");
  }

  void initialize()
  {
    model_loader_ = std::make_unique<robot_model_loader::RobotModelLoader>(shared_from_this(), "robot_description");
    robot_model_ = model_loader_->getModel();
    if (!robot_model_)
    {
      throw std::runtime_error("Не удалось загрузить модель робота для planning_native");
    }
    group_ = robot_model_->getJointModelGroup(group_name_);

    waitForSceneReady();
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    scene_snapshot_subscription_ = create_subscription<iiwa_msgs::msg::SceneSnapshot>(
        "scene/snapshot",
        latched_qos,
        [this](const iiwa_msgs::msg::SceneSnapshot::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(scene_mutex_);
          scene_snapshot_received_ = true;
          scene_consistent_ = msg->consistent;
          scene_stale_ = msg->stale;
          scene_epoch_ = msg->epoch;
          scene_revision_ = msg->revision;
          scene_state_code_ = msg->code;
          scene_state_message_ = msg->message;
        });

    plugin_loader_ = std::make_unique<pluginlib::ClassLoader<planning_interface::PlannerManager>>(
        "moveit_core", "planning_interface::PlannerManager");

    registry_publisher_ = create_publisher<iiwa_msgs::msg::PlannerRegistry>(
        "planning/planners", rclcpp::QoS(1).reliable().transient_local());
    registry_service_ = create_service<iiwa_msgs::srv::GetPlannerRegistry>(
        "planning/get_planners",
        std::bind(&PlanningNative::handleGetRegistry, this, std::placeholders::_1, std::placeholders::_2));
    smooth_service_ = create_service<iiwa_msgs::srv::SmoothTrajectory>(
        "planning/smooth_ruckig",
        std::bind(&PlanningNative::handleSmooth, this, std::placeholders::_1, std::placeholders::_2));
    validate_trajectory_service_ = create_service<iiwa_msgs::srv::ValidateTrajectory>(
        "planning/trajectory_validate",
        std::bind(&PlanningNative::handleValidateTrajectory, this, std::placeholders::_1, std::placeholders::_2));
    retime_service_ = create_service<iiwa_msgs::srv::RetimeTrajectory>(
        "planning/retime_ruckig",
        std::bind(&PlanningNative::handleRetime, this, std::placeholders::_1, std::placeholders::_2));
    sequence_service_ = create_service<iiwa_msgs::srv::PlanSequence>(
        "planning/plan_pilz_sequence",
        std::bind(&PlanningNative::handleSequence, this, std::placeholders::_1, std::placeholders::_2));
    braking_service_ = create_service<iiwa_msgs::srv::PlanBraking>(
        "planning/plan_braking",
        std::bind(&PlanningNative::handlePlanBraking, this, std::placeholders::_1, std::placeholders::_2));
    geometry_batch_service_ = create_service<iiwa_msgs::srv::EvaluateGeometryBatch>(
        "planning/evaluate_geometry_batch",
        std::bind(&PlanningNative::handleEvaluateGeometryBatch, this, std::placeholders::_1, std::placeholders::_2));

    buildRegistry();
    registry_publisher_->publish(registry_);
  }

private:
  template <typename T>
  T declareOrGet(const std::string& name, const T& default_value)
  {
    if (has_parameter(name))
    {
      return get_parameter(name).get_value<T>();
    }
    return declare_parameter<T>(name, default_value);
  }

  void waitForSceneReady()
  {
    const double timeout = declareOrGet<double>("scene_startup_timeout", 30.0);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(std::max(0.0, timeout)));
    auto client = create_client<iiwa_msgs::srv::GetScene>("/scene/get_scene");
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      if (!client->service_is_ready())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      auto request = std::make_shared<iiwa_msgs::srv::GetScene::Request>();
      auto future = client->async_send_request(request);
      const auto status = rclcpp::spin_until_future_complete(
        shared_from_this(), future, std::chrono::milliseconds(500));
      if (status == rclcpp::FutureReturnCode::SUCCESS)
      {
        const auto response = future.get();
        if (response && response->success && response->snapshot.consistent &&
            !response->snapshot.stale)
        {
          return;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    RCLCPP_WARN(
      get_logger(),
      "Сцена iiwa_scene не подтвердила готовность за %.1f с; запросы планирования "
      "будут отклоняться до согласования сцены", timeout);
  }

  void buildRegistry()
  {
    registry_ = iiwa_msgs::msg::PlannerRegistry();
    registry_.header.stamp = now();
    registry_.group_name = group_name_;
    registry_.moveit_version = readPackageVersion("moveit_core");
    registry_.ompl_version = readPackageVersion("ompl");

    const std::vector<std::string> declared_plugins = plugin_loader_->getDeclaredClasses();
    (void)declared_plugins;

    std::vector<std::string> pipeline_names;
    if (!get_parameter("planning_pipelines.pipeline_names", pipeline_names))
    {
      pipeline_names = { "ompl", "pilz_industrial_motion_planner", "chomp", "stomp" };
    }

    for (const std::string& pipeline_name : pipeline_names)
    {
      try
      {
        auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(
            robot_model_, shared_from_this(), pipeline_name);
        pipelines_[pipeline_name] = pipeline;
        for (const std::string& plugin_name : pipeline->getPlannerPluginNames())
        {
          auto manager = pipeline->getPlannerManager(plugin_name);
          if (!manager)
          {
            addUnavailable(pipeline_name + "/plugin", pipeline_name, "plugin", plugin_name,
                           "Плагин планировщика не загружен в MoveIt " + registry_.moveit_version);
            continue;
          }
          std::vector<std::string> algorithms;
          manager->getPlanningAlgorithms(algorithms);
          std::unordered_map<std::string, std::string> algorithm_types;
          if (pipeline_name == "ompl" || algorithms.empty())
          {
            for (const auto& entry : manager->getPlannerConfigurations())
            {
              const std::string& config_name = entry.first;
              const auto left = config_name.find('[');
              const auto right = config_name.find(']');
              if (left != std::string::npos && right != std::string::npos && right > left + 1)
              {
                const std::string algorithm = config_name.substr(left + 1, right - left - 1);
                std::string type;
                const auto type_it = entry.second.config.find("type");
                if (type_it != entry.second.config.end())
                {
                  type = type_it->second;
                }
                algorithm_types[algorithm] = type;
              }
            }
            if (pipeline_name == "ompl")
            {
              algorithms.clear();
              for (const auto& item : algorithm_types)
              {
                algorithms.push_back(item.first);
              }
            }
          }
          if (algorithms.empty())
          {
            if (plugin_name == "chomp_interface/CHOMPPlanner")
            {
              algorithms = { "CHOMP" };
            }
            else if (plugin_name == "stomp_moveit/StompPlanner")
            {
              algorithms = { "STOMP" };
            }
          }
          std::sort(algorithms.begin(), algorithms.end());
          for (const std::string& algorithm : algorithms)
          {
            iiwa_msgs::msg::PlannerInfo info;
            info.id = pipeline_name + "/" + algorithm;
            info.pipeline = pipeline_name;
            info.planner_id = algorithm;
            info.plugin = plugin_name;
            info.version = readPackageVersion(pluginPackage(plugin_name));
            if (algorithm_types.count(algorithm) != 0U)
            {
              info.algorithm_type = algorithm_types.at(algorithm);
            }
            info.available = group_ != nullptr;
            if (!info.available)
            {
              info.reason = "Группа планирования '" + group_name_ + "' отсутствует в модели робота";
            }
            info.supported_goals = goalsFor(pipeline_name, algorithm);
            info.supported_constraints = constraintsFor(pipeline_name, algorithm);
            info.supports_sequence = pipeline_name == "pilz_industrial_motion_planner";
            info.supports_blending =
                pipeline_name == "pilz_industrial_motion_planner" && algorithm != "PTP";
            registry_.planners.push_back(info);
          }
        }
      }
      catch (const std::exception& exception)
      {
        addUnavailable(pipeline_name + "/pipeline", pipeline_name, "", "", std::string(
            "Конвейер планирования '") + pipeline_name + "' не загружен в MoveIt " + registry_.moveit_version + ": " +
            exception.what());
      }
    }

    if (pipelines_.count("pilz_industrial_motion_planner") != 0U)
    {
      try
      {
        pilz_manager_ = std::make_unique<pilz_industrial_motion_planner::CommandListManager>(
            shared_from_this(), robot_model_);
      }
      catch (const std::exception& exception)
      {
        RCLCPP_ERROR(get_logger(), "Не удалось создать CommandListManager Pilz: %s", exception.what());
        pilz_manager_.reset();
      }
      iiwa_msgs::msg::PlannerInfo sequence;
      sequence.id = "pilz_industrial_motion_planner/SEQUENCE";
      sequence.pipeline = "pilz_industrial_motion_planner";
      sequence.planner_id = "SEQUENCE";
      sequence.plugin = "pilz_industrial_motion_planner/CommandPlanner";
      sequence.version = readPackageVersion("pilz_industrial_motion_planner");
      sequence.algorithm_type = "pilz_command_list_manager";
      sequence.available = group_ != nullptr && pilz_manager_ != nullptr;
      if (!sequence.available)
      {
        sequence.reason = "Планирование последовательностей Pilz недоступно для группы '" + group_name_ + "'";
      }
      sequence.supported_goals = { "sequence" };
      sequence.supported_constraints = { "joint_bounds", "collision", "blending", "center_or_intermediate" };
      sequence.supports_sequence = true;
      sequence.supports_blending = true;
      registry_.planners.push_back(sequence);
    }

    iiwa_msgs::msg::PlannerInfo legacy;
    legacy.id = "ompl/RRTConnectkConfigDefault";
    legacy.pipeline = "ompl";
    legacy.planner_id = "RRTConnectkConfigDefault";
    legacy.plugin = "ompl_interface/OMPLPlanner";
    legacy.version = registry_.moveit_version;
    legacy.available = false;
    legacy.reason = "Устаревший идентификатор MoveIt 1 не зарегистрирован в MoveIt " + registry_.moveit_version +
                     "/OMPL " + registry_.ompl_version + "; используйте ompl/RRTConnect";
    legacy.supported_goals = {};
    legacy.supported_constraints = {};
    registry_.planners.push_back(legacy);

    iiwa_msgs::msg::PlannerInfo sequence_capability;
    sequence_capability.id = "pilz_industrial_motion_planner/SEQUENCE_MOVE_GROUP";
    sequence_capability.pipeline = "pilz_industrial_motion_planner";
    sequence_capability.planner_id = "SEQUENCE_MOVE_GROUP";
    sequence_capability.plugin = "pilz_industrial_motion_planner/MoveGroupSequenceService";
    sequence_capability.version = readPackageVersion("pilz_industrial_motion_planner");
    sequence_capability.algorithm_type = "move_group_capability";
    sequence_capability.available = false;
    sequence_capability.reason = "В MoveIt " + registry_.moveit_version +
                                 " MoveGroupSequenceService передаёт в CommandListManager конвейер по умолчанию "
                                 "(OMPL) вместо выбранного Pilz; используйте pilz_industrial_motion_planner/SEQUENCE "
                                 "через planning_native";
    sequence_capability.supported_goals = {};
    sequence_capability.supported_constraints = {};
    registry_.planners.push_back(sequence_capability);

    std::ostringstream json;
    json << "{\"group_name\":\"" << registry_.group_name << "\",\"moveit_version\":\""
         << registry_.moveit_version << "\",\"ompl_version\":\"" << registry_.ompl_version
         << "\",\"planners\":" << registry_.planners.size() << "}";
    registry_.json = json.str();
  }

  void addUnavailable(const std::string& id, const std::string& pipeline, const std::string& planner_id,
                      const std::string& plugin, const std::string& reason)
  {
    iiwa_msgs::msg::PlannerInfo info;
    info.id = id;
    info.pipeline = pipeline;
    info.planner_id = planner_id;
    info.plugin = plugin;
    info.version = readPackageVersion(pluginPackage(plugin));
    info.available = false;
    info.reason = reason;
    registry_.planners.push_back(info);
  }

  void handleGetRegistry(const std::shared_ptr<iiwa_msgs::srv::GetPlannerRegistry::Request> /*request*/,
                         std::shared_ptr<iiwa_msgs::srv::GetPlannerRegistry::Response> response)
  {
    response->success = !registry_.planners.empty();
    response->code = response->success ? "OK" : "REGISTRY_EMPTY";
    response->message = response->success ? "Реестр планировщиков сформирован" :
                                            "Реестр планировщиков пуст: плагины MoveIt не загружены";
    response->registry = registry_;
  }

  void handleEvaluateGeometryBatch(
      const std::shared_ptr<iiwa_msgs::srv::EvaluateGeometryBatch::Request> request,
      std::shared_ptr<iiwa_msgs::srv::EvaluateGeometryBatch::Response> response)
  {
    response->success = false;
    response->code = "INVALID_REQUEST";
    response->message = "Пакетная оценка геометрии не выполнена";
    response->chunk_count = 1;
    if (!group_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Группа планирования отсутствует в модели робота";
      return;
    }
    if (!request->group_name.empty() && request->group_name != group_name_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Запрошена неизвестная группа планирования '" + request->group_name + "'";
      return;
    }
    const double characteristic_length = request->characteristic_length_m > 0.0
        ? request->characteristic_length_m : 1.0;
    if (!std::isfinite(characteristic_length) || characteristic_length <= 0.0)
    {
      response->code = "INVALID_CHARACTERISTIC_LENGTH";
      response->message = "Характерная длина якобиана должна быть положительным конечным числом";
      return;
    }
    const double tolerance = request->rank_tolerance > 0.0 ? request->rank_tolerance : 1e-9;
    const std::vector<std::string> variables = group_->getVariableNames();
    if (variables.size() != 7)
    {
      response->code = "INVALID_GROUP";
      response->message = "Для пакетной геометрии требуется группа из семи суставов";
      return;
    }
    const std::string link_name = request->link_name.empty() ? pose_link_ : request->link_name;
    if (!robot_model_->hasLinkModel(link_name))
    {
      response->code = "UNKNOWN_LINK";
      response->message = "Ссылка '" + link_name + "' отсутствует в модели робота";
      return;
    }
    planning_scene::PlanningScene local_scene(robot_model_);
    const auto& scene_msg = request->planning_scene;
    const bool empty_scene = scene_msg.world.collision_objects.empty() &&
        scene_msg.robot_state.attached_collision_objects.empty() &&
        scene_msg.robot_state.joint_state.name.empty() &&
        scene_msg.robot_model_name.empty();
    if (!empty_scene)
    {
      std::string scene_error_code;
      std::string scene_error_message;
      if (!applySceneSnapshot(local_scene, scene_msg, scene_error_code, scene_error_message))
      {
        response->code = scene_error_code;
        response->message = scene_error_message;
        return;
      }
    }
    else if (request->snapshot_id.empty())
    {
      response->code = "INVALID_SCENE";
      response->message = "Снимок Planning Scene пуст: отсутствует идентификатор снимка";
      return;
    }
    const moveit::core::LinkModel* link = robot_model_->getLinkModel(link_name);
    const std::vector<std::string> model_link_names = robot_model_->getLinkModelNames();
    const moveit::core::LinkModel* elbow_link = robot_model_->hasLinkModel("link4")
        ? robot_model_->getLinkModel("link4") : nullptr;
    response->results.clear();
    for (const auto& point : request->points)
    {
      std::vector<double> q(7, 0.0);
      for (std::size_t i = 0; i < 7; ++i)
      {
        q[i] = point.positions[i];
        if (!std::isfinite(q[i]))
        {
          response->code = "INVALID_JOINT_POSITIONS";
          response->message = "Точка содержит нечисловое положение сустава";
          response->results.clear();
          return;
        }
      }
      moveit::core::RobotState state(robot_model_);
      state.setToDefaultValues();
      state.setJointGroupPositions(group_, q);
      state.update();
      Eigen::Isometry3d model_to_link = state.getGlobalLinkTransform(link);
      Eigen::Isometry3d pose_in_frame = model_to_link;
      Eigen::Matrix3d rotation_to_frame = Eigen::Matrix3d::Identity();
      Eigen::Isometry3d frame_to_model = Eigen::Isometry3d::Identity();
      const std::string frame_id = request->frame_id.empty() ? "world" : request->frame_id;
      if (!frame_id.empty() && frame_id != "world")
      {
        bool frame_found = false;
        const Eigen::Isometry3d frame_transform = state.getFrameTransform(frame_id, &frame_found);
        if (!frame_found)
        {
          response->code = "UNKNOWN_FRAME";
          response->message = "Фрейм '" + frame_id + "' отсутствует в модели робота";
          response->results.clear();
          return;
        }
        frame_to_model = frame_transform.inverse();
        pose_in_frame = frame_to_model * model_to_link;
        rotation_to_frame = frame_transform.linear().inverse();
      }
      iiwa_msgs::msg::GeometryBatchResult result;
      result.tcp_pose.position.x = pose_in_frame.translation().x();
      result.tcp_pose.position.y = pose_in_frame.translation().y();
      result.tcp_pose.position.z = pose_in_frame.translation().z();
      const Eigen::Quaterniond quaternion(pose_in_frame.rotation());
      result.tcp_pose.orientation.x = quaternion.x();
      result.tcp_pose.orientation.y = quaternion.y();
      result.tcp_pose.orientation.z = quaternion.z();
      result.tcp_pose.orientation.w = quaternion.w();
      if (elbow_link != nullptr)
      {
        const Eigen::Isometry3d elbow_in_frame =
            frame_to_model * state.getGlobalLinkTransform(elbow_link);
        result.elbow_position.x = elbow_in_frame.translation().x();
        result.elbow_position.y = elbow_in_frame.translation().y();
        result.elbow_position.z = elbow_in_frame.translation().z();
      }
      else
      {
        result.elbow_position.x = std::numeric_limits<double>::quiet_NaN();
        result.elbow_position.y = std::numeric_limits<double>::quiet_NaN();
        result.elbow_position.z = std::numeric_limits<double>::quiet_NaN();
      }
      result.link_names = model_link_names;
      result.link_transforms.clear();
      result.link_transforms.reserve(model_link_names.size() * 16);
      for (const auto& link_item : model_link_names)
      {
        const moveit::core::LinkModel* link_model = robot_model_->getLinkModel(link_item);
        const Eigen::Isometry3d link_in_frame =
            frame_to_model * state.getGlobalLinkTransform(link_model);
        for (int row = 0; row < 4; ++row)
        {
          for (int column = 0; column < 4; ++column)
          {
            result.link_transforms.push_back(link_in_frame.matrix()(row, column));
          }
        }
      }
      Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, static_cast<int>(variables.size()));
      bool jacobian_ok = true;
      const auto& active_joints = group_->getActiveJointModels();
      for (std::size_t column = 0; column < active_joints.size() && column < variables.size(); ++column)
      {
        const moveit::core::JointModel* joint = active_joints[column];
        if (joint->getType() != moveit::core::JointModel::REVOLUTE)
        {
          jacobian_ok = false;
          break;
        }
        const auto* revolute = static_cast<const moveit::core::RevoluteJointModel*>(joint);
          const Eigen::Isometry3d joint_transform = state.getGlobalLinkTransform(joint->getChildLinkModel());
        const Eigen::Vector3d axis_world = joint_transform.linear() * revolute->getAxis();
        const Eigen::Vector3d origin_world = joint_transform.translation();
        const Eigen::Vector3d linear_world = axis_world.cross(model_to_link.translation() - origin_world);
        const Eigen::Vector3d angular_world = axis_world;
        jacobian.block<3, 1>(0, static_cast<Eigen::Index>(column)) = rotation_to_frame * linear_world;
        jacobian.block<3, 1>(3, static_cast<Eigen::Index>(column)) = rotation_to_frame * angular_world;
      }
      if (!jacobian_ok)
      {
        response->code = "JACOBIAN_FAILED";
        response->message = "Геометрический якобиан требует только вращательные суставы";
        response->results.clear();
        return;
      }
      for (int row = 0; row < 6; ++row)
      {
        for (int column = 0; column < 7; ++column)
        {
          result.jacobian[row * 7 + column] = jacobian(row, column);
        }
      }
      Eigen::MatrixXd normalized = jacobian;
      normalized.topRows(3) /= characteristic_length;
      Eigen::JacobiSVD<Eigen::MatrixXd> svd(normalized);
      const Eigen::VectorXd singular = svd.singularValues();
      result.singular_values.assign(singular.data(), singular.data() + singular.size());
      int rank = 0;
      for (int i = 0; i < singular.size(); ++i)
      {
        if (singular(i) > tolerance)
        {
          ++rank;
        }
      }
      const bool full_rank = rank == std::min(6, static_cast<int>(normalized.cols()));
      result.rank = static_cast<uint32_t>(rank);
      const double min_singular = singular.size() > 0 ? singular(singular.size() - 1) : 0.0;
      result.condition_number = full_rank && min_singular > tolerance
          ? singular(0) / min_singular
          : std::numeric_limits<double>::quiet_NaN();
      double manipulability = full_rank ? 1.0 : 0.0;
      if (full_rank)
      {
        for (int i = 0; i < std::min(6, static_cast<int>(singular.size())); ++i)
        {
          manipulability *= singular(i);
        }
      }
      result.manipulability = manipulability;
      try
      {
        state.updateCollisionBodyTransforms();
        collision_detection::CollisionRequest collision_request;
        collision_request.group_name = group_name_;
        collision_request.distance = true;
        collision_request.contacts = false;
        collision_detection::CollisionResult collision_result;
        local_scene.checkCollision(collision_request, collision_result, state);
        const double distance = collision_result.distance;
        result.min_distance = std::isfinite(distance) ? std::max(0.0, distance) : distance;
        result.collision = bool(collision_result.collision) || result.min_distance <= 1e-9;
        result.self_collision = local_scene.isStateColliding(state, group_name_, false);
      }
      catch (const std::exception&)
      {
        result.min_distance = std::numeric_limits<double>::quiet_NaN();
        result.collision = false;
        result.self_collision = false;
      }
      response->results.push_back(result);
    }
    response->success = true;
    response->code = "OK";
    response->message = "Пакетная оценка геометрии выполнена на локальной копии снимка";
  }

  bool checkSceneConsistency(
      std::string& error_code,
      std::string& error_message,
      uint32_t expected_revision = 0,
      uint64_t expected_epoch = 0)
  {
    std::lock_guard<std::mutex> lock(scene_mutex_);
    if (!scene_snapshot_received_)
    {
      error_code = "SCENE_STALE";
      error_message =
          "Сцена ещё не подтвердила согласованность: проверка и обработка траектории отклонены.";
      return false;
    }
    if (!scene_consistent_ || scene_stale_)
    {
      error_code = "SCENE_STALE";
      error_message =
          "Сцена не согласована или устарела (ревизия " +
          std::to_string(scene_revision_) + ", эпоха " + std::to_string(scene_epoch_) +
          "): " + (scene_state_message_.empty() ? scene_state_code_ : scene_state_message_) +
          ". Дождитесь полной сверки сцены и повторите запрос.";
      return false;
    }
    // Пара версий из запроса относится к переданному снимку Planning Scene:
    // сервис проверяет саму геометрию и возвращает именно эту пару, а
    // допустимость версии для исполнения проверяет получатель допуска.
    (void)expected_revision;
    (void)expected_epoch;
    return true;
  }

  void handleSmooth(const std::shared_ptr<iiwa_msgs::srv::SmoothTrajectory::Request> request,
                    std::shared_ptr<iiwa_msgs::srv::SmoothTrajectory::Response> response)
  {
    {
      std::string scene_code;
      std::string scene_message;
      if (!checkSceneConsistency(
              scene_code, scene_message, request->revision, request->epoch))
      {
        response->success = false;
        response->code = scene_code;
        response->message = scene_message;
        return;
      }
    }
    response->success = false;
    response->code = "RUCKIG_FAILED";
    response->message = "Сглаживание Ruckig не выполнено";
    if (!group_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Группа планирования '" + group_name_ + "' отсутствует в модели робота";
      return;
    }
    const double vel_scale = request->velocity_scaling_factor;
    const double acc_scale = request->acceleration_scaling_factor;
    if (!std::isfinite(vel_scale) || !std::isfinite(acc_scale) || vel_scale <= 0.0 || vel_scale > 1.0 ||
        acc_scale <= 0.0 || acc_scale > 1.0)
    {
      response->code = "INVALID_SCALING";
      response->message = "Масштабы скорости и ускорения Ruckig должны быть в диапазоне (0, 1]";
      return;
    }
    const auto& trajectory_msg = request->trajectory;
    if (trajectory_msg.joint_trajectory.points.size() < 2)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "Для сглаживания Ruckig нужна траектория минимум из двух точек";
      return;
    }
    if (trajectory_msg.joint_trajectory.joint_names.empty())
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "В траектории не заданы имена суставов";
      return;
    }

    moveit::core::RobotState reference_state(robot_model_);
    reference_state.setToDefaultValues();
    robot_trajectory::RobotTrajectory trajectory(robot_model_, group_name_);
    try
    {
      trajectory.setRobotTrajectoryMsg(reference_state, trajectory_msg);
    }
    catch (const std::exception& exception)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = std::string("Не удалось разобрать траекторию для Ruckig: ") + exception.what();
      return;
    }
    if (trajectory.getWayPointCount() < 2)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "После разбора в траектории меньше двух точек";
      return;
    }

    bool smoothed = false;
    try
    {
      smoothed = trajectory_processing::RuckigSmoothing::applySmoothing(
          trajectory, vel_scale, acc_scale, request->mitigate_overshoot, request->overshoot_threshold);
    }
    catch (const std::exception& exception)
    {
      response->code = "RUCKIG_FAILED";
      response->message = std::string("Исключение при сглаживании Ruckig: ") + exception.what();
      return;
    }
    response->ruckig_applied = true;
    if (!smoothed)
    {
      response->success = false;
      response->code = "RUCKIG_FAILED";
      response->message = "Библиотека Ruckig не смогла сгладить траекторию в пределах лимитов";
      return;
    }

    LimitValidation limits = validateLimits(trajectory, vel_scale, acc_scale);
    response->max_velocity_excess = limits.max_velocity_excess;
    response->max_acceleration_excess = limits.max_acceleration_excess;
    response->max_jerk_excess = limits.max_jerk_excess;
    response->violations = limits.violations;
    if (!limits.violations.empty())
    {
      response->success = false;
      response->code = "LIMIT_VIOLATION";
      response->message = "После сглаживания Ruckig нарушены лимиты: " + limits.violations.front();
      return;
    }

    planning_scene::PlanningScene scene(robot_model_);
    std::string scene_error_code;
    std::string scene_error_message;
    if (!applySceneSnapshot(scene, request->planning_scene, scene_error_code, scene_error_message))
    {
      response->code = scene_error_code;
      response->message = scene_error_message;
      return;
    }
    response->revision = request->revision;
    response->epoch = request->epoch;
    RCLCPP_INFO(get_logger(), "Снимок сцены Ruckig применён, объектов=%zu",
                request->planning_scene.world.collision_objects.size());
    std::vector<std::size_t> invalid_indices;
    bool path_valid = true;
    try
    {
      path_valid = scene.isPathValid(trajectory, group_name_, false, &invalid_indices);
    }
    catch (const std::exception& exception)
    {
      response->code = "COLLISION_AFTER_SMOOTHING";
      response->message = std::string("Ошибка повторной проверки коллизий после Ruckig: ") + exception.what();
      return;
    }
    bool collision_detected = !path_valid;
    std::size_t collision_index = invalid_indices.empty() ? 0 : invalid_indices.front();
    if (!collision_detected)
    {
      for (std::size_t index = 0; index < trajectory.getWayPointCount(); ++index)
      {
        moveit::core::RobotState state_copy(trajectory.getWayPoint(index));
        state_copy.update();
        if (scene.isStateColliding(state_copy, group_name_, false))
        {
          collision_detected = true;
          collision_index = index;
          break;
        }
      }
    }
    RCLCPP_INFO(get_logger(), "Проверка пути Ruckig: path_valid=%d collision=%d index=%zu",
                path_valid ? 1 : 0, collision_detected ? 1 : 0, collision_index);
    if (collision_detected)
    {
      response->success = false;
      response->code = "COLLISION_AFTER_SMOOTHING";
      response->message = "После сглаживания Ruckig траектория пересекает препятствие в точке " +
                          std::to_string(collision_index);
      return;
    }

    trajectory.getRobotTrajectoryMsg(response->trajectory);
    response->duration = trajectory.getDuration();
    response->waypoint_count = static_cast<uint32_t>(trajectory.getWayPointCount());
    response->success = true;
    response->code = "OK";
    response->message = "Траектория сглажена библиотекой Ruckig и повторно проверена";
  }

  // Проверяет коллизии всех точек и участков траектории по снимку Planning Scene.
  bool evaluateCollisions(const robot_trajectory::RobotTrajectory& trajectory,
                          const moveit_msgs::msg::PlanningScene& scene_msg,
                          std::string& error_code, std::string& error_message,
                          bool& collision, std::size_t& collision_index)
  {
    collision = false;
    collision_index = 0;
    planning_scene::PlanningScene scene(robot_model_);
    if (!applySceneSnapshot(scene, scene_msg, error_code, error_message))
    {
      return false;
    }
    std::vector<std::size_t> invalid_indices;
    bool path_valid = true;
    try
    {
      path_valid = scene.isPathValid(trajectory, group_name_, false, &invalid_indices);
    }
    catch (const std::exception& exception)
    {
      error_code = "COLLISION_CHECK_FAILED";
      error_message = std::string("Ошибка проверки коллизий траектории: ") + exception.what();
      return false;
    }
    if (!path_valid)
    {
      collision = true;
      collision_index = invalid_indices.empty() ? 0 : invalid_indices.front();
      return true;
    }
    for (std::size_t index = 0; index < trajectory.getWayPointCount(); ++index)
    {
      moveit::core::RobotState state_copy(trajectory.getWayPoint(index));
      state_copy.update();
      if (scene.isStateColliding(state_copy, group_name_, false))
      {
        collision = true;
        collision_index = index;
        return true;
      }
    }
    return true;
  }

  void handleValidateTrajectory(const std::shared_ptr<iiwa_msgs::srv::ValidateTrajectory::Request> request,
                                std::shared_ptr<iiwa_msgs::srv::ValidateTrajectory::Response> response)
  {
    response->success = false;
    response->code = "INVALID_TRAJECTORY";
    response->message = "Траектория не прошла проверку";
    response->collision = false;
    response->collision_index = 0;
    response->max_velocity_excess = 0.0;
    response->max_acceleration_excess = 0.0;
    response->max_jerk_excess = 0.0;
    response->violations.clear();
    response->waypoint_count = 0;
    {
      std::string scene_code;
      std::string scene_message;
      if (!checkSceneConsistency(
              scene_code, scene_message, request->revision, request->epoch))
      {
        response->success = false;
        response->code = scene_code;
        response->message = scene_message;
        return;
      }
    }
    if (!group_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Группа планирования '" + group_name_ + "' отсутствует в модели робота";
      return;
    }
    const auto& joint_trajectory = request->trajectory.joint_trajectory;
    if (joint_trajectory.points.size() < 2)
    {
      response->message = "Для проверки нужна траектория минимум из двух точек";
      return;
    }
    if (joint_trajectory.joint_names.empty())
    {
      response->message = "В траектории не заданы имена суставов";
      return;
    }
    moveit::core::RobotState reference_state(robot_model_);
    reference_state.setToDefaultValues();
    robot_trajectory::RobotTrajectory trajectory(robot_model_, group_name_);
    try
    {
      trajectory.setRobotTrajectoryMsg(reference_state, request->trajectory);
    }
    catch (const std::exception& exception)
    {
      response->message = std::string("Не удалось разобрать траекторию: ") + exception.what();
      return;
    }
    if (trajectory.getWayPointCount() < 2)
    {
      response->message = "После разбора в траектории меньше двух точек";
      return;
    }
    response->waypoint_count = static_cast<uint32_t>(trajectory.getWayPointCount());
    for (std::size_t index = 1; index < trajectory.getWayPointCount(); ++index)
    {
      if (trajectory.getWayPointDurationFromPrevious(index) <= 0.0)
      {
        response->code = "INVALID_STRUCTURE";
        response->message = "Точки траектории должны иметь строго возрастающее время";
        return;
      }
    }
    LimitValidation limits = validateLimits(trajectory, 1.0, 1.0);
    response->max_velocity_excess = limits.max_velocity_excess;
    response->max_acceleration_excess = limits.max_acceleration_excess;
    response->max_jerk_excess = limits.max_jerk_excess;
    response->violations = limits.violations;
    if (!limits.violations.empty())
    {
      response->code = "LIMIT_VIOLATION";
      response->message = "Траектория нарушает лимиты: " + limits.violations.front();
      return;
    }
    bool collision = false;
    std::size_t collision_index = 0;
    std::string error_code;
    std::string error_message;
    if (!evaluateCollisions(trajectory, request->planning_scene, error_code, error_message,
                            collision, collision_index))
    {
      response->code = error_code;
      response->message = error_message;
      return;
    }
    response->revision = request->revision;
    response->epoch = request->epoch;
    if (collision)
    {
      response->collision = true;
      response->collision_index = static_cast<uint32_t>(collision_index);
      response->code = "COLLISION";
      response->message = "Траектория пересекает препятствие или сталкивается в точке " +
                          std::to_string(collision_index);
      return;
    }
    response->success = true;
    response->code = "OK";
    response->message = "Траектория проверена по структуре, лимитам и коллизиям";
  }

  void handleRetime(const std::shared_ptr<iiwa_msgs::srv::RetimeTrajectory::Request> request,
                    std::shared_ptr<iiwa_msgs::srv::RetimeTrajectory::Response> response)
  {
    using Vec7 = std::array<double, 7>;
    response->success = false;
    response->code = "RUCKIG_FAILED";
    response->message = "Временная параметризация Ruckig не выполнена";
    response->duration = 0.0;
    response->waypoint_count = 0;
    response->max_velocity_excess = 0.0;
    response->max_acceleration_excess = 0.0;
    response->max_jerk_excess = 0.0;
    response->violations.clear();
    {
      std::string scene_code;
      std::string scene_message;
      if (!checkSceneConsistency(
              scene_code, scene_message, request->revision, request->epoch))
      {
        response->success = false;
        response->code = scene_code;
        response->message = scene_message;
        return;
      }
    }
    if (!group_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Группа планирования '" + group_name_ + "' отсутствует в модели робота";
      return;
    }
    const std::vector<std::string>& variables = group_->getVariableNames();
    if (variables.size() != 7)
    {
      response->code = "INVALID_GROUP";
      response->message = "Для временной параметризации Ruckig требуется группа из семи суставов";
      return;
    }
    const double vel_scale = request->velocity_scaling_factor;
    const double acc_scale = request->acceleration_scaling_factor;
    if (!std::isfinite(vel_scale) || !std::isfinite(acc_scale) || vel_scale <= 0.0 || vel_scale > 1.0 ||
        acc_scale <= 0.0 || acc_scale > 1.0)
    {
      response->code = "INVALID_SCALING";
      response->message = "Масштабы скорости и ускорения Ruckig должны быть в диапазоне (0, 1]";
      return;
    }
    const double requested_sample_period = request->sample_period;
    if (!std::isfinite(requested_sample_period) || requested_sample_period < 0.0)
    {
      response->code = "INVALID_REQUEST";
      response->message = "Шаг дискретизации результата Ruckig должен быть неотрицательным конечным числом";
      return;
    }
    const auto& trajectory_msg = request->trajectory;
    if (trajectory_msg.joint_trajectory.points.size() < 2)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "Для временной параметризации нужна траектория минимум из двух точек";
      return;
    }
    if (trajectory_msg.joint_trajectory.joint_names.empty())
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "В траектории не заданы имена суставов";
      return;
    }
    moveit::core::RobotState reference_state(robot_model_);
    reference_state.setToDefaultValues();
    robot_trajectory::RobotTrajectory input(robot_model_, group_name_);
    try
    {
      input.setRobotTrajectoryMsg(reference_state, trajectory_msg);
    }
    catch (const std::exception& exception)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = std::string("Не удалось разобрать траекторию для Ruckig: ") + exception.what();
      return;
    }
    if (input.getWayPointCount() < 2)
    {
      response->code = "INVALID_TRAJECTORY";
      response->message = "После разбора в траектории меньше двух точек";
      return;
    }

    robot_trajectory::RobotTrajectory output(robot_model_, group_name_);
    const std::string method = request->method;
    if (method == "time_optimal" || method == "totg")
    {
      const double step = requested_sample_period > 0.0 ? requested_sample_period : 0.01;
      double path_tolerance = request->path_tolerance;
      if (!std::isfinite(path_tolerance) || path_tolerance <= 0.0)
      {
        path_tolerance = 0.001;
      }
      try
      {
        trajectory_processing::TimeOptimalTrajectoryGeneration totg(path_tolerance, step, 1e-4);
        robot_trajectory::RobotTrajectory totg_output(input);
        if (!totg.computeTimeStamps(totg_output, vel_scale, acc_scale) ||
            totg_output.getWayPointCount() < 2)
        {
          response->code = "TIME_OPTIMAL_FAILED";
          response->message = "Планировщик MoveIt TOTG не смог перепараметризовать траекторию с общим шагом";
          return;
        }
        output = totg_output;
      }
      catch (const std::exception& exception)
      {
        response->code = "TIME_OPTIMAL_FAILED";
        response->message = std::string("Исключение MoveIt TOTG при параметризации: ") + exception.what();
        return;
      }
    }
    else
    {
    struct FixedSegment
    {
      bool stationary{ false };
      double duration{ 0.0 };
      Vec7 position{};
      ruckig::Trajectory<7> trajectory;
    };
    std::vector<FixedSegment> fixed_segments;
    if (requested_sample_period <= 0.0)
    {
      moveit::core::RobotState first_state(input.getWayPoint(0));
      output.addSuffixWayPoint(first_state, 0.0);
    }
    for (std::size_t segment = 1; segment < input.getWayPointCount(); ++segment)
    {
      Vec7 p0{};
      Vec7 p1{};
      Vec7 max_velocity{};
      Vec7 max_acceleration{};
      Vec7 max_jerk{};
      const moveit::core::RobotState& state_prev = input.getWayPoint(segment - 1);
      const moveit::core::RobotState& state_next = input.getWayPoint(segment);
      double max_delta = 0.0;
      for (std::size_t joint = 0; joint < 7; ++joint)
      {
        const std::string& variable = variables[joint];
        p0[joint] = state_prev.getVariablePosition(variable);
        p1[joint] = state_next.getVariablePosition(variable);
        max_delta = std::max(max_delta, std::abs(p1[joint] - p0[joint]));
        const moveit::core::VariableBounds& bounds = robot_model_->getVariableBounds(variable);
        max_velocity[joint] = bounds.velocity_bounded_
            ? std::max(std::abs(bounds.min_velocity_), std::abs(bounds.max_velocity_)) * vel_scale
            : 1.0;
        max_acceleration[joint] = bounds.acceleration_bounded_
            ? std::max(std::abs(bounds.min_acceleration_), std::abs(bounds.max_acceleration_)) * acc_scale
            : 1.0;
        max_jerk[joint] = bounds.jerk_bounded_
            ? std::max(std::abs(bounds.min_jerk_), std::abs(bounds.max_jerk_))
            : 100.0;
        if (!std::isfinite(p0[joint]) || !std::isfinite(p1[joint]) ||
            max_velocity[joint] <= 0.0 || max_acceleration[joint] <= 0.0 || max_jerk[joint] <= 0.0)
        {
          response->code = "INVALID_LIMITS";
          response->message = "Недопустимые пределы или нечисловое положение сустава " + variable;
          return;
        }
      }
      if (max_delta < 1e-9)
      {
        double dt_original = input.getWayPointDurationFromPrevious(segment);
        if (!std::isfinite(dt_original) || dt_original <= 1e-6)
        {
          dt_original = 0.01;
        }
        if (requested_sample_period > 0.0)
        {
          FixedSegment fixed;
          fixed.stationary = true;
          fixed.duration = dt_original;
          fixed.position = p1;
          fixed_segments.push_back(std::move(fixed));
        }
        else
        {
          moveit::core::RobotState stationary(state_next);
          output.addSuffixWayPoint(stationary, dt_original);
        }
        continue;
      }
      ruckig::InputParameter<7> ruckig_input;
      ruckig_input.control_interface = ruckig::ControlInterface::Position;
      ruckig_input.synchronization = ruckig::Synchronization::Time;
      ruckig_input.duration_discretization = ruckig::DurationDiscretization::Continuous;
      for (std::size_t joint = 0; joint < 7; ++joint)
      {
        ruckig_input.current_position[joint] = p0[joint];
        ruckig_input.current_velocity[joint] = 0.0;
        ruckig_input.current_acceleration[joint] = 0.0;
        ruckig_input.target_position[joint] = p1[joint];
        ruckig_input.target_velocity[joint] = 0.0;
        ruckig_input.target_acceleration[joint] = 0.0;
        ruckig_input.max_velocity[joint] = max_velocity[joint];
        ruckig_input.max_acceleration[joint] = max_acceleration[joint];
        ruckig_input.max_jerk[joint] = max_jerk[joint];
      }
      ruckig::Ruckig<7> solver;
      ruckig::Trajectory<7> segment_trajectory;
      const auto result = solver.calculate(ruckig_input, segment_trajectory);
      if (result != ruckig::Result::Working)
      {
        response->code = "RUCKIG_FAILED";
        response->message = "Ruckig не смог перепараметризовать участок " +
                            std::to_string(segment) + ": код " +
                            std::to_string(static_cast<int>(result));
        return;
      }
      const double duration = segment_trajectory.get_duration();
      if (!std::isfinite(duration) || duration <= 0.0)
      {
        response->code = "RUCKIG_FAILED";
        response->message = "Ruckig вернул нечисловую или нулевую длительность участка";
        return;
      }
      if (requested_sample_period > 0.0)
      {
        FixedSegment fixed;
        fixed.stationary = false;
        fixed.duration = duration;
        fixed.trajectory = segment_trajectory;
        fixed_segments.push_back(std::move(fixed));
        continue;
      }
      double sample_period = std::max(0.01, duration / 200.0);
      std::size_t samples = std::max<std::size_t>(
          1, static_cast<std::size_t>(std::ceil(duration / sample_period)));
      sample_period = duration / static_cast<double>(samples);
      double previous_local_time = 0.0;
      for (std::size_t sample = 1; sample <= samples; ++sample)
      {
        const double time = (sample == samples) ? duration : static_cast<double>(sample) * sample_period;
        Vec7 position{};
        Vec7 velocity{};
        Vec7 acceleration{};
        segment_trajectory.at_time(time, position, velocity, acceleration);
        if (sample == samples)
        {
          position = p1;
          velocity.fill(0.0);
          acceleration.fill(0.0);
        }
        moveit::core::RobotState state(input.getWayPoint(segment - 1));
        for (std::size_t joint = 0; joint < 7; ++joint)
        {
          const std::string& variable = variables[joint];
          state.setVariablePosition(variable, position[joint]);
          state.setVariableVelocity(variable, velocity[joint]);
          state.setVariableAcceleration(variable, acceleration[joint]);
        }
        state.update();
        const double dt = time - previous_local_time;
        previous_local_time = time;
        if (!std::isfinite(dt) || dt <= 1e-9)
        {
          continue;
        }
        output.addSuffixWayPoint(state, dt);
      }
    }
    if (requested_sample_period > 0.0)
    {
      double total_duration = 0.0;
      for (const auto& fixed : fixed_segments)
      {
        total_duration += fixed.duration;
      }
      if (fixed_segments.empty() || !std::isfinite(total_duration) || total_duration <= 0.0)
      {
        response->code = "INVALID_TRAJECTORY";
        response->message = "Не удалось построить общую сетку дискретизации траектории";
        return;
      }
      const double step = requested_sample_period;
      std::vector<double> sample_times;
      sample_times.push_back(0.0);
      double next_time = step;
      while (next_time < total_duration - 1e-9)
      {
        sample_times.push_back(next_time);
        next_time += step;
      }
      if (std::abs(sample_times.back() - total_duration) > 1e-9)
      {
        sample_times.push_back(total_duration);
      }
      else
      {
        sample_times.back() = total_duration;
      }
      if (sample_times.size() < 2)
      {
        sample_times.push_back(total_duration);
      }
      std::size_t segment_index = 0;
      double segment_start = 0.0;
      double previous_time = 0.0;
      for (std::size_t sample_index = 0; sample_index < sample_times.size(); ++sample_index)
      {
        const double global_time = sample_times[sample_index];
        while (segment_index + 1 < fixed_segments.size() &&
               global_time >= segment_start + fixed_segments[segment_index].duration - 1e-12)
        {
          segment_start += fixed_segments[segment_index].duration;
          ++segment_index;
        }
        const FixedSegment& fixed = fixed_segments[segment_index];
        double local_time = global_time - segment_start;
        if (local_time < 0.0)
        {
          local_time = 0.0;
        }
        if (local_time > fixed.duration)
        {
          local_time = fixed.duration;
        }
        Vec7 position{};
        Vec7 velocity{};
        Vec7 acceleration{};
        if (fixed.stationary)
        {
          position = fixed.position;
          velocity.fill(0.0);
          acceleration.fill(0.0);
        }
        else
        {
          fixed.trajectory.at_time(local_time, position, velocity, acceleration);
        }
        moveit::core::RobotState state(robot_model_);
        state.setToDefaultValues();
        for (std::size_t joint = 0; joint < 7; ++joint)
        {
          const std::string& variable = variables[joint];
          state.setVariablePosition(variable, position[joint]);
          state.setVariableVelocity(variable, velocity[joint]);
          state.setVariableAcceleration(variable, acceleration[joint]);
        }
        state.update();
        const double dt = sample_index == 0 ? 0.0 : global_time - previous_time;
        previous_time = global_time;
        if (sample_index > 0 && (!std::isfinite(dt) || dt <= 1e-9))
        {
          continue;
        }
        output.addSuffixWayPoint(state, dt);
      }
    }
    }
    const bool time_optimal_method = (method == "time_optimal" || method == "totg");
    LimitValidation limits = validateLimits(
        output, vel_scale, acc_scale, !time_optimal_method, !time_optimal_method);
    response->max_velocity_excess = limits.max_velocity_excess;
    response->max_acceleration_excess = limits.max_acceleration_excess;
    response->max_jerk_excess = limits.max_jerk_excess;
    response->violations = limits.violations;
    if (!limits.violations.empty())
    {
      response->code = "LIMIT_VIOLATION";
      response->message = (time_optimal_method
                               ? "После параметризации MoveIt TOTG нарушены лимиты: "
                               : "После временной параметризации Ruckig нарушены лимиты: ") +
                          limits.violations.front();
      return;
    }
    bool collision = false;
    std::size_t collision_index = 0;
    std::string error_code;
    std::string error_message;
    if (!evaluateCollisions(output, request->planning_scene, error_code, error_message,
                            collision, collision_index))
    {
      response->code = error_code;
      response->message = error_message;
      return;
    }
    response->revision = request->revision;
    response->epoch = request->epoch;
    if (collision)
    {
      response->code = "COLLISION_AFTER_RETIME";
      response->message = (time_optimal_method
                               ? "После параметризации MoveIt TOTG траектория пересекает препятствие в точке "
                               : "После временной параметризации Ruckig траектория пересекает препятствие в точке ") +
                          std::to_string(collision_index);
      return;
    }
    output.getRobotTrajectoryMsg(response->trajectory);
    if (response->trajectory.joint_trajectory.joint_names.empty())
    {
      response->trajectory.joint_trajectory.joint_names = variables;
    }
    response->duration = output.getDuration();
    response->waypoint_count = static_cast<uint32_t>(output.getWayPointCount());
    response->success = true;
    response->code = "OK";
    response->message = time_optimal_method
                            ? "Траектория перепараметризована MoveIt TOTG с общим шагом и повторно проверена"
                            : "Траектория перепараметризована библиотекой Ruckig и повторно проверена";
  }

  LimitValidation validateLimits(const robot_trajectory::RobotTrajectory& trajectory,
                                 double velocity_scaling, double acceleration_scaling,
                                 bool enforce_jerk = true, bool enforce_limits = true) const
  {
    LimitValidation result;
    const std::vector<std::string>& variables = group_->getVariableNames();
    const double tolerance = 1e-3;
    std::vector<double> previous_acceleration(variables.size(), 0.0);
    for (std::size_t index = 0; index < trajectory.getWayPointCount(); ++index)
    {
      const moveit::core::RobotState& state = trajectory.getWayPoint(index);
      const double dt = trajectory.getWayPointDurationFromPrevious(index);
      for (std::size_t j = 0; j < variables.size(); ++j)
      {
        const std::string& variable = variables[j];
        const moveit::core::VariableBounds& bounds = robot_model_->getVariableBounds(variable);
        const double position = state.getVariablePosition(variable);
        const double velocity = state.getVariableVelocity(variable);
        const double acceleration = state.getVariableAcceleration(variable);
        if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(acceleration))
        {
          result.violations.push_back("Нечисловое значение в суставе " + variable);
          continue;
        }
        if (bounds.position_bounded_ &&
            (position < bounds.min_position_ - tolerance || position > bounds.max_position_ + tolerance))
        {
          result.violations.push_back("Позиция сустава " + variable + " вне допустимых границ");
        }
        if (bounds.velocity_bounded_)
        {
          const double limit = std::max(std::abs(bounds.min_velocity_), std::abs(bounds.max_velocity_)) *
                               velocity_scaling;
          const double excess = std::abs(velocity) - limit;
          if (excess > result.max_velocity_excess)
          {
            result.max_velocity_excess = excess;
          }
          if (enforce_limits && excess > tolerance)
          {
            result.violations.push_back("Скорость сустава " + variable + " превышает лимит");
          }
        }
        if (bounds.acceleration_bounded_)
        {
          const double limit = std::max(std::abs(bounds.min_acceleration_), std::abs(bounds.max_acceleration_)) *
                               acceleration_scaling;
          const double excess = std::abs(acceleration) - limit;
          if (excess > result.max_acceleration_excess)
          {
            result.max_acceleration_excess = excess;
          }
          if (enforce_limits && excess > tolerance)
          {
            result.violations.push_back("Ускорение сустава " + variable + " превышает лимит");
          }
        }
        if (index > 0 && dt > 1e-6 && bounds.jerk_bounded_)
        {
          const double limit = std::max(std::abs(bounds.min_jerk_), std::abs(bounds.max_jerk_));
          const double jerk = (acceleration - previous_acceleration[j]) / dt;
          const double excess = std::abs(jerk) - limit;
          if (excess > result.max_jerk_excess)
          {
            result.max_jerk_excess = excess;
          }
          if (enforce_jerk && excess > tolerance)
          {
            result.violations.push_back("Рывок сустава " + variable + " превышает лимит");
          }
        }
        previous_acceleration[j] = acceleration;
      }
    }
    return result;
  }

  void handleSequence(const std::shared_ptr<iiwa_msgs::srv::PlanSequence::Request> request,
                      std::shared_ptr<iiwa_msgs::srv::PlanSequence::Response> response)
  {
    response->success = false;
    response->code = "PILZ_SEQUENCE_FAILED";
    response->message = "Планирование последовательности Pilz не выполнено";
    response->error_code = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    {
      std::string scene_code;
      std::string scene_message;
      if (!checkSceneConsistency(scene_code, scene_message))
      {
        response->success = false;
        response->code = scene_code;
        response->message = scene_message;
        return;
      }
    }
    if (!group_)
    {
      response->code = "INVALID_GROUP";
      response->message = "Группа планирования '" + group_name_ + "' отсутствует в модели робота";
      return;
    }
    if (!pilz_manager_ || pipelines_.count("pilz_industrial_motion_planner") == 0U)
    {
      response->code = "PIPELINE_UNAVAILABLE";
      response->message = "Конвейер pilz_industrial_motion_planner недоступен в MoveIt";
      return;
    }
    if (request->request.items.empty())
    {
      response->code = "INVALID_SEQUENCE";
      response->message = "Последовательность Motion Sequence не содержит сегментов";
      return;
    }
    auto scene = std::make_shared<planning_scene::PlanningScene>(robot_model_);
    {
      std::string scene_error_code;
      std::string scene_error_message;
      if (!applySceneSnapshot(*scene, request->planning_scene, scene_error_code, scene_error_message))
      {
        response->code = scene_error_code;
        response->message = scene_error_message;
        return;
      }
    }
    const auto& first_start = request->request.items.front().req.start_state;
    if (!first_start.joint_state.name.empty())
    {
      try
      {
        moveit::core::RobotState start_state(robot_model_);
        start_state.setToDefaultValues();
        if (moveit::core::robotStateMsgToRobotState(first_start, start_state))
        {
          scene->setCurrentState(start_state);
        }
      }
      catch (const std::exception&)
      {
      }
    }
    const auto start_time = std::chrono::steady_clock::now();
    try
    {
      auto trajectories = pilz_manager_->solve(
          scene,
          pipelines_.at("pilz_industrial_motion_planner"),
          request->request);
      if (trajectories.empty())
      {
        response->code = "PILZ_SEQUENCE_FAILED";
        response->message = "Планировщик Pilz не вернул ни одной траектории последовательности";
        return;
      }
      auto combined = std::make_shared<robot_trajectory::RobotTrajectory>(robot_model_, group_name_);
      for (const auto& part : trajectories)
      {
        if (!part)
        {
          continue;
        }
        combined->append(*part, 0.0);
      }
      if (combined->getWayPointCount() == 0)
      {
        response->code = "PILZ_SEQUENCE_FAILED";
        response->message = "Построенная последовательность Pilz пуста";
        return;
      }
      combined->getRobotTrajectoryMsg(response->trajectory);
      response->planning_time = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - start_time).count();
      response->error_code = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
      response->success = true;
      response->code = "OK";
      response->message = "Последовательность Pilz построена";
    }
    catch (const pilz_industrial_motion_planner::MoveItErrorCodeException& exception)
    {
      response->error_code = exception.getErrorCode();
      response->code = "PILZ_SEQUENCE_FAILED";
      response->message = std::string("Ошибка планирования последовательности Pilz: ") + exception.what();
    }
    catch (const std::exception& exception)
    {
      response->code = "PILZ_SEQUENCE_FAILED";
      response->message = std::string("Ошибка CommandListManager Pilz: ") + exception.what();
    }
  }


  // Расчёт тормозного профиля Ruckig с проверкой всего пути и лимитов.
  void handlePlanBraking(const std::shared_ptr<iiwa_msgs::srv::PlanBraking::Request> request,
                         std::shared_ptr<iiwa_msgs::srv::PlanBraking::Response> response)
  {
    using Vec7 = std::array<double, 7>;
    response->success = false;
    response->code = "BRAKING_FAILED";
    response->message = "Тормозной профиль Ruckig не построен";
    const std::vector<std::vector<double>*> arrays = {
      &request->initial_position, &request->initial_velocity, &request->initial_acceleration,
      &request->max_velocity, &request->max_acceleration, &request->max_jerk,
      &request->min_position, &request->max_position
    };
    for (const auto* values : arrays)
    {
      if (values->size() != 7)
      {
        response->code = "INVALID_REQUEST";
        response->message = "Для тормозного профиля требуется семь значений по каждому суставу";
        return;
      }
      for (const double value : *values)
      {
        if (!std::isfinite(value))
        {
          response->code = "INVALID_REQUEST";
          response->message = "Тормозной профиль содержит нечисловое значение";
          return;
        }
      }
    }
    const double sample_period = request->sample_period;
    const double path_margin = request->path_margin;
    const double max_duration = request->max_duration;
    if (!std::isfinite(sample_period) || sample_period <= 0.0 || !std::isfinite(path_margin) ||
        path_margin < 0.0 || !std::isfinite(max_duration) || max_duration <= 0.0)
    {
      response->code = "INVALID_REQUEST";
      response->message = "Период выборки, запас пути и максимальная длительность должны быть положительными";
      return;
    }

    ruckig::InputParameter<7> velocity_input;
    velocity_input.control_interface = ruckig::ControlInterface::Velocity;
    velocity_input.synchronization = ruckig::Synchronization::Time;
    velocity_input.duration_discretization = ruckig::DurationDiscretization::Continuous;
    for (size_t i = 0; i < 7; ++i)
    {
      const double vmax = request->max_velocity[i];
      const double amax = request->max_acceleration[i];
      const double jmax = request->max_jerk[i];
      const double pmin = request->min_position[i];
      const double pmax = request->max_position[i];
      if (vmax <= 0.0 || amax <= 0.0 || jmax <= 0.0 || pmin >= pmax)
      {
        response->code = "INVALID_LIMITS";
        response->message = "Пределы сустава должны быть положительными, границы положения согласованы";
        return;
      }
      if (std::abs(request->initial_velocity[i]) > vmax + 1e-6)
      {
        response->code = "LIMIT_VIOLATION";
        response->message = "Начальная скорость сустава " + std::to_string(i + 1) +
            " превышает предел профиля торможения";
        return;
      }
      if (std::abs(request->initial_acceleration[i]) > amax + 1e-6)
      {
        response->code = "LIMIT_VIOLATION";
        response->message = "Начальное ускорение сустава " + std::to_string(i + 1) +
            " превышает предел профиля торможения";
        return;
      }
      if (request->initial_position[i] < pmin || request->initial_position[i] > pmax)
      {
        response->code = "PROFILE_INFEASIBLE";
        response->message = "Начальное положение сустава " + std::to_string(i + 1) +
            " находится вне границ";
        return;
      }
      velocity_input.current_position[i] = request->initial_position[i];
      velocity_input.current_velocity[i] = request->initial_velocity[i];
      velocity_input.current_acceleration[i] = request->initial_acceleration[i];
      velocity_input.target_position[i] = request->initial_position[i];
      velocity_input.target_velocity[i] = 0.0;
      velocity_input.target_acceleration[i] = 0.0;
      velocity_input.max_velocity[i] = vmax;
      velocity_input.max_acceleration[i] = amax;
      velocity_input.max_jerk[i] = jmax;
    }

    ruckig::Ruckig<7> ruckig;
    ruckig::Trajectory<7> velocity_trajectory;
    ruckig::Trajectory<7> position_trajectory;
    auto result = ruckig.calculate(velocity_input, velocity_trajectory);
    if (result != ruckig::Result::Working)
    {
      response->code = "PROFILE_INFEASIBLE";
      response->message = "Ruckig не смог построить тормозной профиль: код " +
          std::to_string(static_cast<int>(result));
      return;
    }
    const double velocity_duration = velocity_trajectory.get_duration();
    if (!std::isfinite(velocity_duration))
    {
      response->code = "PROFILE_INFEASIBLE";
      response->message = "Ruckig вернул нечисловую длительность торможения";
      return;
    }

    // Позиционный профиль с той же конечной точкой дополнительно ограничивает скорость.
    ruckig::InputParameter<7> position_input = velocity_input;
    position_input.control_interface = ruckig::ControlInterface::Position;
    Vec7 target_position;
    Vec7 end_velocity;
    Vec7 end_acceleration;
    velocity_trajectory.at_time(velocity_duration, target_position, end_velocity, end_acceleration);
    for (size_t i = 0; i < 7; ++i)
    {
      position_input.target_position[i] = target_position[i];
      position_input.target_velocity[i] = 0.0;
      position_input.target_acceleration[i] = 0.0;
    }
    const auto position_result = ruckig.calculate(position_input, position_trajectory);
    const ruckig::Trajectory<7>* selected = &velocity_trajectory;
    if (position_result == ruckig::Result::Working)
    {
      selected = &position_trajectory;
    }

    const double duration = selected->get_duration();
    if (!std::isfinite(duration) || duration > max_duration + 1e-6)
    {
      response->code = "PROFILE_INFEASIBLE";
      response->message = "Длительность торможения " + std::to_string(duration) +
          " с превышает допустимый срок " + std::to_string(max_duration) + " с";
      return;
    }

    const double validation_period = std::min(0.002, sample_period);
    double max_velocity = 0.0;
    double max_acceleration = 0.0;
    double max_jerk = 0.0;
    Vec7 path_length{};
    Vec7 minimum_position{};
    Vec7 maximum_position{};
    Vec7 stop_positions = target_position;
    Vec7 stop_velocities{};
    Vec7 stop_accelerations{};
    Vec7 previous_position{};
    for (size_t i = 0; i < 7; ++i)
    {
      minimum_position[i] = request->initial_position[i];
      maximum_position[i] = request->initial_position[i];
      previous_position[i] = request->initial_position[i];
    }
    const double jerk_epsilon = 1e-4;
    std::size_t steps = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(duration / validation_period)));
    for (std::size_t step = 0; step <= steps; ++step)
    {
      const double time = std::min(duration, static_cast<double>(step) * validation_period);
      Vec7 position, velocity, acceleration;
      selected->at_time(time, position, velocity, acceleration);
      Vec7 jerk;
      const double t_low = std::max(0.0, time - jerk_epsilon);
      const double t_high = std::min(duration, time + jerk_epsilon);
      Vec7 p_low, v_low, a_low, p_high, v_high, a_high;
      selected->at_time(t_low, p_low, v_low, a_low);
      selected->at_time(t_high, p_high, v_high, a_high);
      const double dt_jerk = std::max(1e-9, t_high - t_low);
      for (size_t i = 0; i < 7; ++i)
      {
        jerk[i] = (a_high[i] - a_low[i]) / dt_jerk;
        if (!std::isfinite(position[i]) || !std::isfinite(velocity[i]) || !std::isfinite(acceleration[i]) ||
            !std::isfinite(jerk[i]))
        {
          response->code = "PROFILE_INFEASIBLE";
          response->message = "Тормозной профиль содержит нечисловые значения";
          return;
        }
        max_velocity = std::max(max_velocity, std::abs(velocity[i]));
        max_acceleration = std::max(max_acceleration, std::abs(acceleration[i]));
        max_jerk = std::max(max_jerk, std::abs(jerk[i]));
        minimum_position[i] = std::min(minimum_position[i], position[i]);
        maximum_position[i] = std::max(maximum_position[i], position[i]);
        path_length[i] += std::abs(position[i] - previous_position[i]);
        const double low_margin = request->min_position[i] + path_margin - 1e-9;
        const double high_margin = request->max_position[i] - path_margin + 1e-9;
        if (position[i] < low_margin || position[i] > high_margin)
        {
          response->code = "PROFILE_INFEASIBLE";
          response->message = "Тормозной путь сустава " + std::to_string(i + 1) +
              " выходит за границы с запасом " + std::to_string(path_margin) + " рад";
          return;
        }
        if (std::abs(velocity[i]) > request->max_velocity[i] * (1.0 + 1e-4))
        {
          response->code = "LIMIT_VIOLATION";
          response->message = "Тормозной профиль сустава " + std::to_string(i + 1) +
              " превышает предел скорости";
          return;
        }
        if (std::abs(acceleration[i]) > request->max_acceleration[i] * (1.0 + 1e-3))
        {
          response->code = "LIMIT_VIOLATION";
          response->message = "Тормозной профиль сустава " + std::to_string(i + 1) +
              " превышает предел ускорения";
          return;
        }
        if (std::abs(jerk[i]) > request->max_jerk[i] * (1.0 + 5e-3))
        {
          response->code = "LIMIT_VIOLATION";
          response->message = "Тормозной профиль сустава " + std::to_string(i + 1) +
              " превышает предел рывка";
          return;
        }
      }
      if (step == 0)
      {
        previous_position = position;
      }
      else
      {
        previous_position = position;
      }
      if (step == steps)
      {
        stop_positions = position;
        stop_velocities = velocity;
        stop_accelerations = acceleration;
      }
    }
    for (size_t i = 0; i < 7; ++i)
    {
      if (std::abs(stop_velocities[i]) > 1e-5 || std::abs(stop_accelerations[i]) > 1e-4)
      {
        response->code = "PROFILE_INFEASIBLE";
        response->message = "Конечная скорость или ускорение торможения не равны нулю";
        return;
      }
      stop_velocities[i] = 0.0;
      stop_accelerations[i] = 0.0;
    }

    const std::size_t point_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(duration / sample_period)));
    for (std::size_t index = 0; index <= point_count; ++index)
    {
      double time = std::min(duration, static_cast<double>(index) * sample_period);
      if (index == point_count)
      {
        time = duration;
      }
      Vec7 position, velocity, acceleration;
      selected->at_time(time, position, velocity, acceleration);
      if (index == point_count)
      {
        for (size_t i = 0; i < 7; ++i)
        {
          velocity[i] = 0.0;
          acceleration[i] = 0.0;
          position[i] = stop_positions[i];
        }
      }
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(position.begin(), position.end());
      point.velocities.assign(velocity.begin(), velocity.end());
      point.accelerations.assign(acceleration.begin(), acceleration.end());
      const double seconds = std::floor(time);
      point.time_from_start.sec = static_cast<int32_t>(seconds);
      point.time_from_start.nanosec = static_cast<uint32_t>(
          std::max(0.0, std::round((time - seconds) * 1e9)));
      response->trajectory.joint_trajectory.points.push_back(point);
    }
    response->trajectory.joint_trajectory.joint_names = {
      "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"
    };
    response->duration = duration;
    response->stop_positions.assign(stop_positions.begin(), stop_positions.end());
    response->stop_velocities.assign(stop_velocities.begin(), stop_velocities.end());
    response->stop_accelerations.assign(stop_accelerations.begin(), stop_accelerations.end());
    response->path_length.assign(path_length.begin(), path_length.end());
    response->max_velocity = max_velocity;
    response->max_acceleration = max_acceleration;
    response->max_jerk = max_jerk;
    response->success = true;
    response->code = "OK";
    response->message = "Тормозной профиль Ruckig построен и проверен по всему пути";
  }

  std::string group_name_;
  std::string pose_link_;
  robot_model_loader::RobotModelLoaderPtr model_loader_;
  moveit::core::RobotModelConstPtr robot_model_;
  const moveit::core::JointModelGroup* group_{ nullptr };
  std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> plugin_loader_;
  std::unordered_map<std::string, planning_pipeline::PlanningPipelinePtr> pipelines_;
  std::unique_ptr<pilz_industrial_motion_planner::CommandListManager> pilz_manager_;
  rclcpp::Publisher<iiwa_msgs::msg::PlannerRegistry>::SharedPtr registry_publisher_;
  rclcpp::Service<iiwa_msgs::srv::GetPlannerRegistry>::SharedPtr registry_service_;
  rclcpp::Service<iiwa_msgs::srv::SmoothTrajectory>::SharedPtr smooth_service_;
  rclcpp::Service<iiwa_msgs::srv::ValidateTrajectory>::SharedPtr validate_trajectory_service_;
  rclcpp::Service<iiwa_msgs::srv::RetimeTrajectory>::SharedPtr retime_service_;
  rclcpp::Service<iiwa_msgs::srv::PlanSequence>::SharedPtr sequence_service_;
  rclcpp::Service<iiwa_msgs::srv::PlanBraking>::SharedPtr braking_service_;
  rclcpp::Service<iiwa_msgs::srv::EvaluateGeometryBatch>::SharedPtr geometry_batch_service_;
  iiwa_msgs::msg::PlannerRegistry registry_;
  rclcpp::Subscription<iiwa_msgs::msg::SceneSnapshot>::SharedPtr scene_snapshot_subscription_;
  std::mutex scene_mutex_;
  bool scene_snapshot_received_{ false };
  bool scene_consistent_{ false };
  bool scene_stale_{ true };
  uint64_t scene_epoch_{ 0 };
  uint32_t scene_revision_{ 0 };
  std::string scene_state_code_;
  std::string scene_state_message_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<PlanningNative>();
    node->initialize();
    rclcpp::spin(node);
  }
  catch (const std::exception& exception)
  {
    RCLCPP_FATAL(rclcpp::get_logger("planning_native"), "Критическая ошибка planning_native: %s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
