/**
 * @file task_factories.hpp
 * @brief Task factories for MTC pick and place operations
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#pragma once

// System includes
#include <memory>
#include <string>
#include <vector>

// Third-party includes
#include <Eigen/Geometry>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/solvers.h>
#include <rclcpp/rclcpp.hpp>

// Project includes
#include "config_types.hpp"

namespace neo_pick_2_place
{

namespace mtc = moveit::task_constructor;

// =============================================================================
// PLANNER FACTORY
// =============================================================================

/**
 * @brief Factory for creating different types of planners
 */
class PlannerFactory
{
public:
  /**
   * @brief Constructor
   * @param params Robot parameters
   * @param node ROS2 node
   */
  explicit PlannerFactory(const RobotParams & params, rclcpp::Node::SharedPtr node);

  /**
   * @brief Create Cartesian path planner
   * @return Shared pointer to Cartesian path planner
   */
  std::shared_ptr<mtc::solvers::CartesianPath> createCartesianPlanner() const;

  /**
   * @brief Create joint interpolation planner
   * @return Shared pointer to joint interpolation planner
   */
  std::shared_ptr<mtc::solvers::JointInterpolationPlanner> createInterpolationPlanner() const;

  /**
   * @brief Create sampling-based planner
   * @return Shared pointer to pipeline planner
   */
  std::shared_ptr<mtc::solvers::PipelinePlanner> createSamplingPlanner() const;

private:
  const RobotParams & params_;
  rclcpp::Node::SharedPtr node_;
};

// =============================================================================
// PICK TASK FACTORY
// =============================================================================

/**
 * @brief Factory for creating pick task containers
 */
class PickTaskFactory
{
public:
  /**
   * @brief Constructor
   * @param params Robot parameters
   * @param planner_factory Planner factory
   * @param gripper_controller Gripper controller
   * @param node ROS2 node
   */
  PickTaskFactory(const RobotParams & params,
    const PlannerFactory & planner_factory,
    const GripperController & gripper_controller,
    rclcpp::Node::SharedPtr node);

  /**
   * @brief Create pick container
   * @param target_object Target object ID
   * @param object_config Object configuration
   * @param grasp_orientation Grasp orientation
   * @param current_state_ptr Current state stage pointer
   * @param attach_stage_out Output attach stage pointer
   * @param task MTC task
   * @return Unique pointer to serial container
   */
  std::unique_ptr<mtc::SerialContainer> createPickContainer(
    const std::string & target_object,
    const ObjectConfig & object_config,
    const TaskConfig::GraspOrientation & grasp_orientation,
    mtc::Stage * current_state_ptr,
    mtc::Stage *& attach_stage_out,
    const mtc::Task & task) const;

private:
  const RobotParams & params_;
  const PlannerFactory & planner_factory_;
  const GripperController & gripper_controller_;
  rclcpp::Node::SharedPtr node_;

  // Helper methods
  std::vector<std::string> getGroupLinks(const std::string & group, const mtc::Task & task) const;

  rclcpp::Logger logger_{rclcpp::get_logger("pick_factory")};
};

// =============================================================================
// PLACE TASK FACTORY
// =============================================================================

/**
 * @brief Factory for creating place task containers
 */
class PlaceTaskFactory
{
public:
  /**
   * @brief Constructor
   * @param params Robot parameters
   * @param planner_factory Planner factory
   */
  PlaceTaskFactory(const RobotParams & params,
    const PlannerFactory & planner_factory);

  /**
   * @brief Create place container
   * @param target_object Target object ID
   * @param object_config Object configuration
   * @param grasp_orientation Grasp orientation
   * @param place_pose Place pose
   * @param attach_stage Attach stage pointer
   * @param task MTC task
   * @return Unique pointer to serial container
   */
  std::unique_ptr<mtc::SerialContainer> createPlaceContainer(
    const std::string & target_object,
    const ObjectConfig & object_config,
    const TaskConfig::GraspOrientation & grasp_orientation,
    const Pose7 & place_pose,
    mtc::Stage * attach_stage,
    const mtc::Task & task) const;

private:
  const RobotParams & params_;
  const PlannerFactory & planner_factory_;

  // Helper methods
  std::vector<std::string> getGroupLinks(const std::string & group, const mtc::Task & task) const;

  rclcpp::Logger logger_{rclcpp::get_logger("place_factory")};
};

// =============================================================================
// MTC TASK BUILDER
// =============================================================================

/**
 * @brief Builder for MTC pick and place tasks
 */
class MTCTaskBuilder
{
public:
  /**
   * @brief Constructor
   * @param params Robot parameters
   * @param planner_factory Planner factory
   * @param pick_factory Pick task factory
   * @param place_factory Place task factory
   */
  MTCTaskBuilder(const RobotParams & params,
    const PlannerFactory & planner_factory,
    const PickTaskFactory & pick_factory,
    const PlaceTaskFactory & place_factory);

  /**
   * @brief Build pick and place task
   * @param task_config Task configuration
   * @param object_config Object configuration
   * @param node ROS2 node
   * @return MTC task
   */
  mtc::Task buildPickPlaceTask(const TaskConfig & task_config,
    const ObjectConfig & object_config,
    rclcpp::Node::SharedPtr node) const;

private:
  const RobotParams & params_;
  const PlannerFactory & planner_factory_;
  const PickTaskFactory & pick_factory_;
  const PlaceTaskFactory & place_factory_;

  rclcpp::Logger logger_{rclcpp::get_logger("task_builder")};
};

}  // namespace neo_pick_2_place
