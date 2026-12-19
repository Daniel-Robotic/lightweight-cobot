// Нативный узел планирования: реестр плагинов MoveIt, планирование
// последовательностей Pilz через CommandListManager и сглаживание Ruckig
// с повторной проверкой лимитов и коллизий.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/ruckig_traj_smoothing.hpp>
#include <pilz_industrial_motion_planner/command_list_manager.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <iiwa_msgs/msg/planner_info.hpp>
#include <iiwa_msgs/msg/planner_registry.hpp>
#include <iiwa_msgs/srv/get_planner_registry.hpp>
#include <iiwa_msgs/srv/plan_sequence.hpp>
#include <iiwa_msgs/srv/smooth_trajectory.hpp>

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
    sequence_service_ = create_service<iiwa_msgs::srv::PlanSequence>(
        "planning/plan_pilz_sequence",
        std::bind(&PlanningNative::handleSequence, this, std::placeholders::_1, std::placeholders::_2));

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

  void handleSmooth(const std::shared_ptr<iiwa_msgs::srv::SmoothTrajectory::Request> request,
                    std::shared_ptr<iiwa_msgs::srv::SmoothTrajectory::Response> response)
  {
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
    try
    {
      const bool applied = scene.setPlanningSceneMsg(request->planning_scene);
      RCLCPP_INFO(get_logger(), "Снимок сцены Ruckig применён=%d, объектов=%zu",
                  applied ? 1 : 0, request->planning_scene.world.collision_objects.size());
    }
    catch (const std::exception& exception)
    {
      response->code = "INVALID_SCENE";
      response->message = std::string("Не удалось применить снимок Planning Scene: ") + exception.what();
      return;
    }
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

  LimitValidation validateLimits(const robot_trajectory::RobotTrajectory& trajectory,
                                 double velocity_scaling, double acceleration_scaling) const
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
          if (excess > tolerance)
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
          if (excess > tolerance)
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
          if (excess > tolerance)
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
    if (!request->planning_scene.robot_model_name.empty())
    {
      try
      {
        scene->setPlanningSceneMsg(request->planning_scene);
      }
      catch (const std::exception& exception)
      {
        response->code = "INVALID_SCENE";
        response->message = std::string("Не удалось применить снимок Planning Scene: ") + exception.what();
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
  rclcpp::Service<iiwa_msgs::srv::PlanSequence>::SharedPtr sequence_service_;
  iiwa_msgs::msg::PlannerRegistry registry_;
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
