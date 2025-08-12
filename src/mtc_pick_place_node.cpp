/**
 * @file mtc_pick_place_node.cpp
 * @brief Implementation of the main MTC pick and place node
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#include "neo_pick_2_place/mtc_pick_place_node.hpp"
#include <chrono>
#include <thread>

namespace neo_pick_2_place
{

// =============================================================================
// CONSTRUCTOR
// =============================================================================

MTCPickPlaceNode::MTCPickPlaceNode(const rclcpp::NodeOptions & options)
: node_(std::make_shared<rclcpp::Node>("mtc_pick_place_node", options))
{
  RCLCPP_INFO(logger_, "Initializing MTC Pick Place Node");
  declareParameters();
}

// =============================================================================
// PUBLIC METHODS
// =============================================================================

bool MTCPickPlaceNode::initialize()
{
  try {
    // Load all configuration files
    if (!loadConfiguration()) {
      RCLCPP_ERROR(logger_, "Failed to load configuration");
      return false;
    }

    // Validate configuration consistency
    if (!config_manager_->validateConfiguration()) {
      RCLCPP_ERROR(logger_, "Configuration validation failed");
      return false;
    }

    // Initialize all components
    const auto & params = config_manager_->getRobotParams();

    // Create factories and controllers
    planner_factory_ = std::make_unique<PlannerFactory>(params, node_);
    gripper_controller_ = std::make_unique<GripperController>(params);
    pick_factory_ = std::make_unique<PickTaskFactory>(params, *planner_factory_, *gripper_controller_, node_);
    place_factory_ = std::make_unique<PlaceTaskFactory>(params, *planner_factory_);
    task_builder_ = std::make_unique<MTCTaskBuilder>(params, *planner_factory_,
      *pick_factory_, *place_factory_);

    // Setup planning scene
    if (!setupPlanningScene()) {
      RCLCPP_ERROR(logger_, "Failed to setup planning scene");
      return false;
    }

    RCLCPP_INFO(logger_, "Node initialization completed successfully");
    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Initialization failed: %s", e.what());
    return false;
  }
}

void MTCPickPlaceNode::executeAllTasks()
{
  const auto & tasks = config_manager_->getTasks();

  if (tasks.empty()) {
    RCLCPP_WARN(logger_, "No tasks to execute");
    return;
  }

  RCLCPP_INFO(logger_, "Starting execution of %zu tasks", tasks.size());

  size_t successful_tasks = 0;
  for (size_t i = 0; i < tasks.size(); ++i) {
    const auto & task_config = tasks[i];

    RCLCPP_INFO(logger_, "Executing task %zu/%zu: %s",
      i + 1, tasks.size(), task_config.object_id.c_str());

    const auto * object_config = config_manager_->getObject(task_config.object_id);
    if (!object_config) {
      RCLCPP_ERROR(logger_, "Object configuration not found: %s", task_config.object_id.c_str());
      continue;
    }

    if (executeTaskWithRetries(task_config, *object_config)) {  // Try 3 times
      successful_tasks++;
      RCLCPP_INFO(logger_, "Task %zu completed successfully", i + 1);
    } else {
      RCLCPP_ERROR(logger_, "Task %zu failed after all retries", i + 1);
    }

    // Small delay between tasks
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }

  RCLCPP_INFO(logger_, "Task execution completed: %zu/%zu successful",
    successful_tasks, tasks.size());
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCPickPlaceNode::getNodeBaseInterface() const
{
  return node_->get_node_base_interface();
}

// =============================================================================
// PRIVATE METHODS
// =============================================================================

void MTCPickPlaceNode::declareParameters()
{
  // YAML configuration files
  node_->declare_parameter("mtc_params_file", "");
  node_->declare_parameter("targets_file", "");
  node_->declare_parameter("planning_scene_file", "");

  // Get parameter values
  mtc_params_file_ = node_->get_parameter("mtc_params_file").as_string();
  targets_file_ = node_->get_parameter("targets_file").as_string();
  planning_scene_file_ = node_->get_parameter("planning_scene_file").as_string();

  RCLCPP_INFO(logger_, "Configuration files:");
  RCLCPP_INFO(logger_, "  MTC params: %s", mtc_params_file_.c_str());
  RCLCPP_INFO(logger_, "  Targets: %s", targets_file_.c_str());
  RCLCPP_INFO(logger_, "  Planning scene: %s", planning_scene_file_.c_str());
}

bool MTCPickPlaceNode::loadConfiguration()
{
  config_manager_ = std::make_unique<ConfigurationManager>();

  // Load robot parameters
  if (!mtc_params_file_.empty()) {
    if (!config_manager_->loadRobotParams(mtc_params_file_)) {
      return false;
    }
  } else {
    RCLCPP_WARN(logger_, "No MTC parameters file specified, using defaults");
  }

  // Load targets and tasks
  if (!targets_file_.empty()) {
    if (!config_manager_->loadTargetsAndTasks(targets_file_)) {
      return false;
    }
  } else {
    RCLCPP_ERROR(logger_, "Targets file is required");
    return false;
  }

  // Load planning scene (optional)
  if (!planning_scene_file_.empty()) {
    if (!config_manager_->loadPlanningScene(planning_scene_file_)) {
      RCLCPP_WARN(logger_, "Failed to load planning scene, continuing without static objects");
    }
  } else {
    RCLCPP_WARN(logger_, "No planning scene file specified");
  }

  return true;
}

bool MTCPickPlaceNode::setupPlanningScene()
{
  try {
    planning_scene_interface_ = std::make_unique<moveit::planning_interface::PlanningSceneInterface>();

    // Wait for planning scene interface to be ready
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

    // Add static collision objects from planning scene file
    const auto & static_objects = config_manager_->getCollisionObjects();
    for (const auto & obj_config : static_objects) {
      collision_objects.push_back(obj_config.toCollisionObject());
    }

    // Add task objects to planning scene
    const auto & tasks = config_manager_->getTasks();
    for (const auto & task_config : tasks) {
      const auto * object_config = config_manager_->getObject(task_config.object_id);
      if (object_config) {
        moveit_msgs::msg::CollisionObject collision_obj;
        collision_obj.header.frame_id = config_manager_->getRobotParams().table_frame;
        collision_obj.id = object_config->id;

        shape_msgs::msg::SolidPrimitive primitive;
        if (object_config->type == ObjectConfig::Type::Cylinder) {
          primitive.type = primitive.CYLINDER;
          primitive.dimensions = {object_config->cylinder.height, object_config->cylinder.radius};
        } else if (object_config->type == ObjectConfig::Type::Box) {
          primitive.type = primitive.BOX;
          primitive.dimensions = {object_config->box.x, object_config->box.y, object_config->box.z};
        }

        collision_obj.primitives.push_back(primitive);
        collision_obj.primitive_poses.push_back(object_config->pose.toROSPose());
        collision_obj.operation = collision_obj.ADD;

        collision_objects.push_back(collision_obj);
      }
    }

    // Apply all collision objects to planning scene
    if (!collision_objects.empty()) {
      planning_scene_interface_->applyCollisionObjects(collision_objects);
      RCLCPP_INFO(logger_, "Applied %zu collision objects to planning scene", collision_objects.size());
    }

    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Failed to setup planning scene: %s", e.what());
    return false;
  }
}

bool MTCPickPlaceNode::executeTask(const TaskConfig & task_config, const ObjectConfig & object_config)
{
  try {
    auto mtc_task = task_builder_->buildPickPlaceTask(task_config, object_config, node_);

    // Enable introspection for debugging
    mtc_task.enableIntrospection(true);

    // Get introspection interface
    auto & introspection = mtc_task.introspection();

    mtc_task.init();

    // Publish task structure immediately
    introspection.publishTaskDescription();

    RCLCPP_INFO(logger_, "Planning task for object: %s", task_config.object_id.c_str());
    const auto & params = config_manager_->getRobotParams();
    auto plan_result = mtc_task.plan(params.task_execution.planning_attempts);

    // Always publish state (success or failure)
    introspection.publishTaskState();

    if (plan_result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(logger_, "Planning failed (error: %d), publishing debug info...", plan_result.val);

      // Detailed stage analysis
      auto stages = mtc_task.stages();
      RCLCPP_INFO(logger_, "=== STAGE ANALYSIS ===");

      for (size_t i = 0; i < stages->numChildren(); ++i) {
        auto stage = stages->operator[](i);
        size_t num_solutions = stage->solutions().size();

        if (num_solutions == 0) {
          RCLCPP_ERROR(logger_, "FAILED Stage %zu: '%s' - NO SOLUTIONS", i, stage->name().c_str());
        } else {
          RCLCPP_INFO(logger_, "SUCCESS Stage %zu: '%s' - %zu solutions", i, stage->name().c_str(), num_solutions);
        }

        // Publish individual stage solutions
        for (const auto & solution : stage->solutions()) {
          if (solution) {
            introspection.publishSolution(*solution);
          }
        }
      }

      // Force publish and wait for RViz
      RCLCPP_INFO(logger_, "Debug info published. Open RViz to view failed planning attempts.");
      RCLCPP_INFO(logger_, "RViz topics: /moveit_task_constructor_msgs/task_description and /moveit_task_constructor_msgs/task_state");

      return false;
    }

    // Success case
    RCLCPP_INFO(logger_, "Planning succeeded with %zu solutions", mtc_task.solutions().size());

    auto solution = mtc_task.solutions().front();
    if (!solution) {
      RCLCPP_ERROR(logger_, "First solution is null!");
      return false;
    }

    // Publish successful solution
    introspection.publishSolution(*solution);

    // Execute the task
    RCLCPP_INFO(logger_, "Executing task for object: %s", task_config.object_id.c_str());
    auto result = mtc_task.execute(*solution);

    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(logger_, "Task execution failed (error: %d)", result.val);
      return false;
    }

    RCLCPP_INFO(logger_, "Task completed successfully for object: %s", task_config.object_id.c_str());
    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Exception during task execution: %s", e.what());
    return false;
  }
}

bool MTCPickPlaceNode::executeTaskWithRetries(const TaskConfig & task_config, const ObjectConfig & object_config)
{
  const auto & params = config_manager_->getRobotParams();
  const int max_retries = params.task_execution.max_retries;
  const double retry_delay = params.task_execution.retry_delay_seconds;

  for (int attempt = 1; attempt <= max_retries + 1; ++attempt) {
    RCLCPP_INFO(logger_, "Attempt %d/%d for object: %s", attempt, max_retries, task_config.object_id.c_str());

    if (executeTask(task_config, object_config)) {
      RCLCPP_INFO(logger_, "SUCCESS on attempt %d", attempt);
      return true;
    }

    RCLCPP_WARN(logger_, "FAILED attempt %d, retrying...", attempt);

    if (attempt < max_retries) {  // Don't wait after last attempt
      RCLCPP_INFO(logger_, "Waiting %.1f seconds before retry...", retry_delay);
      std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(retry_delay * 1000)));
    }
  }

  RCLCPP_ERROR(logger_, "FAILED all %d attempts for %s", max_retries, task_config.object_id.c_str());
  return false;
}

}  // namespace neo_pick_2_place
