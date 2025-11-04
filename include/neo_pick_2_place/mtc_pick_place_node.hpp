/**
 * @file mtc_pick_place_node.hpp
 * @brief Main node class for MTC pick and place operations
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#pragma once

#include "config_types.hpp"
#include "task_factories.hpp"
#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <memory>

namespace neo_pick_2_place
{

// =============================================================================
// MAIN NODE CLASS
// =============================================================================

/**
 * @brief Main node class for MTC pick and place operations
 * 
 * This class manages the complete pick and place workflow using MoveIt Task Constructor.
 * It handles configuration loading, planning scene setup, and task execution with
 * retry mechanisms.
 */
class MTCPickPlaceNode
{
public:
  /**
   * @brief Constructor
   * @param options ROS2 node options
   */
  explicit MTCPickPlaceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

  /**
   * @brief Initialize the node and all components
   * @return true if successful, false otherwise
   */
  bool initialize();

  /**
   * @brief Execute all configured tasks
   */
  void executeAllTasks();

  /**
   * @brief Get the ROS2 node
   * @return Shared pointer to the node
   */
  rclcpp::Node::SharedPtr getNode() const { return node_; }

  /**
   * @brief Get the node base interface
   * @return Shared pointer to the node base interface
   */
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface() const;

private:
  // Core components
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<ConfigurationManager> config_manager_;
  std::unique_ptr<PlannerFactory> planner_factory_;
  std::unique_ptr<GripperController> gripper_controller_;
  std::unique_ptr<PickTaskFactory> pick_factory_;
  std::unique_ptr<PlaceTaskFactory> place_factory_;
  std::unique_ptr<MTCTaskBuilder> task_builder_;

  // Planning scene
  std::unique_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;

  // Configuration file paths (from parameters)
  std::string mtc_params_file_;
  std::string targets_file_;
  std::string planning_scene_file_;

  /**
   * @brief Declare ROS2 parameters
   */
  void declareParameters();

  /**
   * @brief Load all configuration files
   * @return true if successful, false otherwise
   */
  bool loadConfiguration();

  /**
   * @brief Setup planning scene with collision objects
   * @return true if successful, false otherwise
   */
  bool setupPlanningScene();

  /**
   * @brief Execute a single task
   * @param task_config Task configuration
   * @param object_config Object configuration
   * @return true if successful, false otherwise
   */
  bool executeTask(const TaskConfig & task_config, const ObjectConfig & object_config);

  /**
   * @brief Execute a task with retry mechanism
   * @param task_config Task configuration
   * @param object_config Object configuration
   * @return true if successful, false otherwise
   */
  bool executeTaskWithRetries(const TaskConfig & task_config, const ObjectConfig & object_config);

  rclcpp::Logger logger_{rclcpp::get_logger("mtc_pick_place_node")};
};

}  // namespace neo_pick_2_place
