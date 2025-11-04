/**
 * @file config_types.hpp
 * @brief Configuration types and structures for MTC pick and place tasks
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <geometry_msgs/msg/pose.hpp>

namespace neo_pick_2_place
{

// =============================================================================
// STRUCTS FOR POSES AND DIMENSIONS
// =============================================================================

/**
 * @brief 7-dimensional pose representation (position + quaternion)
 */
struct Pose7
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double qw{1.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};

  /**
   * @brief Convert to ROS2 geometry_msgs::msg::Pose
   * @return ROS2 pose message
   */
  geometry_msgs::msg::Pose toROSPose() const;
};

/**
 * @brief Box dimensions structure
 */
struct BoxDimensions
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/**
 * @brief Cylinder dimensions structure
 */
struct CylinderDimensions
{
  double height{0.0};
  double radius{0.0};
};

// =============================================================================
// CONFIGURATION STRUCTS
// =============================================================================

/**
 * @brief Object configuration for pick and place tasks
 */
struct ObjectConfig
{
  std::string id;
  enum class Type
  {
    Cylinder,
    Box
  } type;

  // Dimensions (only relevant fields will be set based on type)
  CylinderDimensions cylinder;
  BoxDimensions box;

  Pose7 pose;

  /**
   * @brief Get grasp size for the object
   * @return Diameter for cylinder, max(x,y) for box
   */
  double getGraspSize() const;
};

/**
 * @brief Task configuration for pick and place operations
 */
struct TaskConfig
{
  std::string object_id;
  enum class GraspOrientation
  {
    Vertical,
    Horizontal,
    Both
  } grasp_orientation;
  Pose7 place_pose;
};

/**
 * @brief Robot parameters configuration
 */
struct RobotParams
{
  // Groups and frames
  std::string arm_group{"ur_manipulator"};
  std::string hand_group{"gripper"};
  std::string eef_name{"endeffector"};
  std::string ik_frame{"neo_gripper_mount_link"};
  std::string world_frame{"base_link"};
  std::string table_frame{"base_link"};

  // SRDF states
  std::string ready_pose{"up"};
  std::string intermediate_pose{"intermediate_pose"};
  std::string gripper_open_pose{"open"};

  // Gripper model
  std::string gripper_joint_name{"robotiq_85_left_knuckle_joint"};
  double gripper_max_opening{0.085};
  double gripper_joint_max{0.793};
  double gripper_clearance{0.005};

  // Speed scaling
  struct
  {
    double velocity{0.1};
    double acceleration{0.1};
    double step{0.01};
  } cartesian;

  struct
  {
    double velocity{0.4};
    double acceleration{0.4};
  } sampling;

  struct
  {
    double velocity{0.6};
    double acceleration{0.6};
  } interpolation;

  // Grasp offsets
  struct
  {
    double vertical_z_offset{-0.15};
    double horizontal_z_offset{0.15};
  } grasp_offsets;

  // Task execution parameters
  struct
  {
    int max_retries{3};
    double retry_delay_seconds{2.0};
    double planning_timeout{10.0};
    int planning_attempts{5};
    bool reset_gripper_between_tasks{true};
    bool reset_planning_scene_between_retries{false};
  } task_execution;
};

/**
 * @brief Collision object configuration
 */
struct CollisionObjectConfig
{
  std::string id;
  std::string frame;
  enum class Type
  {
    Box,
    Cylinder
  } type;
  std::vector<double> dimensions;
  Pose7 pose;

  /**
   * @brief Convert to MoveIt collision object
   * @return MoveIt collision object message
   */
  moveit_msgs::msg::CollisionObject toCollisionObject() const;
};

// =============================================================================
// CONFIGURATION MANAGER
// =============================================================================

/**
 * @brief Manages configuration loading and validation
 */
class ConfigurationManager
{
public:
  ConfigurationManager() = default;

  /**
   * @brief Load robot parameters from YAML file
   * @param yaml_path Path to YAML configuration file
   * @return true if successful, false otherwise
   */
  bool loadRobotParams(const std::string & yaml_path);

  /**
   * @brief Load targets and tasks from YAML file
   * @param yaml_path Path to YAML configuration file
   * @return true if successful, false otherwise
   */
  bool loadTargetsAndTasks(const std::string & yaml_path);

  /**
   * @brief Load planning scene from YAML file
   * @param yaml_path Path to YAML configuration file
   * @return true if successful, false otherwise
   */
  bool loadPlanningScene(const std::string & yaml_path);

  /**
   * @brief Get robot parameters
   * @return Reference to robot parameters
   */
  const RobotParams & getRobotParams() const { return robot_params_; }

  /**
   * @brief Get tasks
   * @return Reference to tasks vector
   */
  const std::vector<TaskConfig> & getTasks() const { return tasks_; }

  /**
   * @brief Get collision objects
   * @return Reference to collision objects vector
   */
  const std::vector<CollisionObjectConfig> & getCollisionObjects() const { return collision_objects_; }

  /**
   * @brief Get object by ID
   * @param id Object ID
   * @return Pointer to object config or nullptr if not found
   */
  const ObjectConfig * getObject(const std::string & id) const;

  /**
   * @brief Validate configuration consistency
   * @return true if valid, false otherwise
   */
  bool validateConfiguration() const;

private:
  RobotParams robot_params_;
  std::map<std::string, ObjectConfig> objects_;
  std::vector<TaskConfig> tasks_;
  std::vector<CollisionObjectConfig> collision_objects_;

  rclcpp::Logger logger_{rclcpp::get_logger("config_manager")};
};

// =============================================================================
// GRIPPER CONTROLLER
// =============================================================================

/**
 * @brief Controls gripper operations
 */
class GripperController
{
public:
  /**
   * @brief Constructor
   * @param params Robot parameters
   */
  explicit GripperController(const RobotParams & params);

  /**
   * @brief Calculate joint goal for given object size
   * @param object_size Size of the object to grasp
   * @return Joint goal value
   */
  double calculateJointGoal(double object_size) const;

  /**
   * @brief Get joint map for MoveTo stage
   * @param object_size Size of the object to grasp
   * @return Joint map with joint names and goals
   */
  std::map<std::string, double> getJointMap(double object_size) const;

private:
  const RobotParams & params_;
};

// =============================================================================
// YAML UTILITIES
// =============================================================================

namespace yaml_utils
{
/**
 * @brief Parse pose from YAML node
 * @param node YAML node containing pose data
 * @return Parsed pose
 */
Pose7 parsePose(const YAML::Node & node);

/**
 * @brief Parse cylinder dimensions from YAML node
 * @param node YAML node containing cylinder dimensions
 * @return Parsed cylinder dimensions
 */
CylinderDimensions parseCylinderDims(const YAML::Node & node);

/**
 * @brief Parse box dimensions from YAML node
 * @param node YAML node containing box dimensions
 * @return Parsed box dimensions
 */
BoxDimensions parseBoxDims(const YAML::Node & node);

/**
 * @brief Load YAML file
 * @param path Path to YAML file
 * @return YAML node
 */
YAML::Node loadYamlFile(const std::string & path);
}  // namespace yaml_utils

}  // namespace neo_pick_2_place
