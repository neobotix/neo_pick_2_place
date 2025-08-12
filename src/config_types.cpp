/**
 * @file config_types.cpp
 * @brief Implementation of configuration types and structures for MTC pick and place tasks
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#include "neo_pick_2_place/config_types.hpp"
#include <fstream>
#include <stdexcept>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace neo_pick_2_place
{

// =============================================================================
// POSE7 IMPLEMENTATION
// =============================================================================

geometry_msgs::msg::Pose Pose7::toROSPose() const
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = qw;
  pose.orientation.x = qx;
  pose.orientation.y = qy;
  pose.orientation.z = qz;
  return pose;
}

// =============================================================================
// OBJECT CONFIG IMPLEMENTATION
// =============================================================================

double ObjectConfig::getGraspSize() const
{
  switch (type) {
    case Type::Cylinder:
      return 2.0 * cylinder.radius;  // diameter
    case Type::Box:
      return std::max(box.x, box.y);  // larger dimension
    default:
      return 0.0;
  }
}

// =============================================================================
// COLLISION OBJECT CONFIG IMPLEMENTATION
// =============================================================================

moveit_msgs::msg::CollisionObject CollisionObjectConfig::toCollisionObject() const
{
  moveit_msgs::msg::CollisionObject object;
  object.header.frame_id = frame;
  object.id = id;

  shape_msgs::msg::SolidPrimitive primitive;

  if (type == Type::Cylinder) {
    primitive.type = primitive.CYLINDER;
    for (size_t i = 0; i < dimensions.size() && i < primitive.dimensions.max_size(); ++i) {
      primitive.dimensions.push_back(dimensions[i]);
    }  // [height, radius]
  } else if (type == Type::Box) {
    primitive.type = primitive.BOX;
    for (size_t i = 0; i < dimensions.size() && i < primitive.dimensions.max_size(); ++i) {
      primitive.dimensions.push_back(dimensions[i]);
    }  // [x, y, z]
  }

  object.primitives.push_back(primitive);
  object.primitive_poses.push_back(pose.toROSPose());
  object.operation = object.ADD;

  return object;
}

// =============================================================================
// CONFIGURATION MANAGER IMPLEMENTATION
// =============================================================================

bool ConfigurationManager::loadRobotParams(const std::string & yaml_path)
{
  try {
    YAML::Node root = yaml_utils::loadYamlFile(yaml_path);

    // Groups and frames
    if (root["groups"]) {
      auto groups = root["groups"];
      if (groups["arm"]) {
        robot_params_.arm_group = groups["arm"].as<std::string>();
      }
      if (groups["hand"]) {
        robot_params_.hand_group = groups["hand"].as<std::string>();
      }
      if (groups["eef"]) {
        robot_params_.eef_name = groups["eef"].as<std::string>();
      }
    }

    if (root["frames"]) {
      auto frames = root["frames"];
      if (frames["hand"]) {
        robot_params_.ik_frame = frames["hand"].as<std::string>();
      }
      if (frames["world"]) {
        robot_params_.world_frame = frames["world"].as<std::string>();
      }
      if (frames["table"]) {
        robot_params_.table_frame = frames["table"].as<std::string>();
      }
    }

    // Group states
    if (root["group_states"]) {
      auto states = root["group_states"];
      if (states["ready"]) {
        robot_params_.ready_pose = states["ready"].as<std::string>();
      }
      if (states["intermediate"]) {
        robot_params_.intermediate_pose = states["intermediate"].as<std::string>();
      }
      if (states["gripper_open"]) {
        robot_params_.gripper_open_pose = states["gripper_open"].as<std::string>();
      }
    }

    // Gripper
    if (root["gripper"]) {
      auto gripper = root["gripper"];
      if (gripper["joint_name"]) {
        robot_params_.gripper_joint_name = gripper["joint_name"].as<std::string>();
      }
      if (gripper["max_opening"]) {
        robot_params_.gripper_max_opening = gripper["max_opening"].as<double>();
      }
      if (gripper["joint_max"]) {
        robot_params_.gripper_joint_max = gripper["joint_max"].as<double>();
      }
      if (gripper["clearance"]) {
        robot_params_.gripper_clearance = gripper["clearance"].as<double>();
      }
    }

    // Speed scaling
    if (root["speed_scaling"]) {
      auto speed = root["speed_scaling"];
      if (speed["cartesian"]) {
        auto cart = speed["cartesian"];
        if (cart["velocity"]) {
          robot_params_.cartesian.velocity = cart["velocity"].as<double>();
        }
        if (cart["acceleration"]) {
          robot_params_.cartesian.acceleration = cart["acceleration"].as<double>();
        }
        if (cart["step"]) {
          robot_params_.cartesian.step = cart["step"].as<double>();
        }
      }
      if (speed["sampling"]) {
        auto samp = speed["sampling"];
        if (samp["velocity"]) {
          robot_params_.sampling.velocity = samp["velocity"].as<double>();
        }
        if (samp["acceleration"]) {
          robot_params_.sampling.acceleration = samp["acceleration"].as<double>();
        }
      }
      if (speed["interpolation"]) {
        auto interp = speed["interpolation"];
        if (interp["velocity_home"]) {
          robot_params_.interpolation.velocity = interp["velocity_home"].as<double>();
        }
        if (interp["acceleration_home"]) {
          robot_params_.interpolation.acceleration = interp["acceleration_home"].as<double>();
        }
      }
    }

    // Grasp offsets
    if (root["grasp_offsets"]) {
      auto offsets = root["grasp_offsets"];
      if (offsets["vertical_z_offset"]) {
        robot_params_.grasp_offsets.vertical_z_offset = offsets["vertical_z_offset"].as<double>();
      }
      if (offsets["horizontal_z_offset"]) {
        robot_params_.grasp_offsets.horizontal_z_offset = offsets["horizontal_z_offset"].as<double>();
      }
    }

    // Task execution parameters
    if (root["task_execution"]) {
      auto task_exec = root["task_execution"];
      if (task_exec["max_retries"]) {
        robot_params_.task_execution.max_retries = task_exec["max_retries"].as<int>();
      }
      if (task_exec["retry_delay_seconds"]) {
        robot_params_.task_execution.retry_delay_seconds = task_exec["retry_delay_seconds"].as<double>();
      }
      if (task_exec["planning_timeout"]) {
        robot_params_.task_execution.planning_timeout = task_exec["planning_timeout"].as<double>();
      }
      if (task_exec["planning_attempts"]) {
        robot_params_.task_execution.planning_attempts = task_exec["planning_attempts"].as<int>();
      }
      if (task_exec["reset_gripper_between_tasks"]) {
        robot_params_.task_execution.reset_gripper_between_tasks = task_exec["reset_gripper_between_tasks"].as<bool>();
      }
      if (task_exec["reset_planning_scene_between_retries"]) {
        robot_params_.task_execution.reset_planning_scene_between_retries = task_exec["reset_planning_scene_between_retries"].as<bool>();
      }
    }

    RCLCPP_INFO(logger_, "Successfully loaded robot parameters from: %s", yaml_path.c_str());
    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Failed to load robot parameters: %s", e.what());
    return false;
  }
}

bool ConfigurationManager::loadTargetsAndTasks(const std::string & yaml_path)
{
  try {
    YAML::Node root = yaml_utils::loadYamlFile(yaml_path);

    // Load objects
    if (root["objects"] && root["objects"].IsMap()) {
      for (auto it = root["objects"].begin(); it != root["objects"].end(); ++it) {
        const std::string id = it->first.as<std::string>();
        const YAML::Node obj_node = it->second;

        ObjectConfig obj;
        obj.id = id;

        const std::string type = obj_node["type"].as<std::string>();
        const YAML::Node dimensions = obj_node["dimensions"];

        if (type == "cylinder") {
          obj.type = ObjectConfig::Type::Cylinder;
          obj.cylinder = yaml_utils::parseCylinderDims(dimensions);
        } else if (type == "box") {
          obj.type = ObjectConfig::Type::Box;
          obj.box = yaml_utils::parseBoxDims(dimensions);
        } else {
          RCLCPP_ERROR(logger_, "Unknown object type '%s' for object '%s'", type.c_str(), id.c_str());
          continue;
        }

        obj.pose = yaml_utils::parsePose(obj_node["pose"]);
        objects_[id] = obj;
      }
    }

    // Load tasks
    if (root["tasks"] && root["tasks"].IsSequence()) {
      for (const auto & task_node : root["tasks"]) {
        TaskConfig task;
        task.object_id = task_node["object"].as<std::string>();

        const std::string grasp_str = task_node["grasp_orientation"].as<std::string>();
        if (grasp_str == "vertical") {
          task.grasp_orientation = TaskConfig::GraspOrientation::Vertical;
        } else if (grasp_str == "horizontal") {
          task.grasp_orientation = TaskConfig::GraspOrientation::Horizontal;
        } else {
          task.grasp_orientation = TaskConfig::GraspOrientation::Both;
        }

        task.place_pose = yaml_utils::parsePose(task_node["place_pose"]);
        tasks_.push_back(task);
      }
    }

    RCLCPP_INFO(logger_, "Loaded %zu objects and %zu tasks from: %s",
      objects_.size(), tasks_.size(), yaml_path.c_str());
    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Failed to load targets and tasks: %s", e.what());
    return false;
  }
}

bool ConfigurationManager::loadPlanningScene(const std::string & yaml_path)
{
  try {
    YAML::Node root = yaml_utils::loadYamlFile(yaml_path);

    if (root["collision_objects"] && root["collision_objects"].IsSequence()) {
      for (const auto & obj_node : root["collision_objects"]) {
        CollisionObjectConfig obj;
        obj.id = obj_node["id"].as<std::string>();
        obj.frame = obj_node["frame"].as<std::string>();

        const std::string type = obj_node["primitive"].as<std::string>();
        obj.type = (type == "box") ? CollisionObjectConfig::Type::Box : CollisionObjectConfig::Type::Cylinder;

        for (const auto & dim : obj_node["dimensions"]) {
          obj.dimensions.push_back(dim.as<double>());
        }

        obj.pose = yaml_utils::parsePose(obj_node["pose"]);
        collision_objects_.push_back(obj);
      }
    }

    RCLCPP_INFO(logger_, "Loaded %zu collision objects from: %s",
      collision_objects_.size(), yaml_path.c_str());
    return true;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Failed to load planning scene: %s", e.what());
    return false;
  }
}

const ObjectConfig * ConfigurationManager::getObject(const std::string & id) const
{
  auto it = objects_.find(id);
  return (it == objects_.end()) ? nullptr : &it->second;
}

bool ConfigurationManager::validateConfiguration() const
{
  // Check that all task objects exist
  for (const auto & task : tasks_) {
    if (objects_.find(task.object_id) == objects_.end()) {
      RCLCPP_ERROR(logger_, "Task references unknown object: %s", task.object_id.c_str());
      return false;
    }
  }

  RCLCPP_INFO(logger_, "Configuration validation passed");
  return true;
}

// =============================================================================
// GRIPPER CONTROLLER IMPLEMENTATION
// =============================================================================

GripperController::GripperController(const RobotParams & params)
: params_(params)
{
}

double GripperController::calculateJointGoal(double object_size) const
{
  double desired_opening = std::clamp(object_size + params_.gripper_clearance,
    0.0, params_.gripper_max_opening);
  double closure = params_.gripper_max_opening - desired_opening;
  double raw_goal = (closure / params_.gripper_max_opening) * params_.gripper_joint_max;

  return raw_goal;
}

std::map<std::string, double> GripperController::getJointMap(double object_size) const
{
  return {{params_.gripper_joint_name, calculateJointGoal(object_size)}};
}

// =============================================================================
// YAML UTILITIES IMPLEMENTATION
// =============================================================================

namespace yaml_utils
{

Pose7 parsePose(const YAML::Node & node)
{
  Pose7 pose{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0};  // Default values

  if (!node) {
    return pose;
  }

  if (node.IsSequence()) {
    // Array format: [x, y, z, qw, qx, qy, qz]
    if (node.size() >= 7) {
      pose.x = node[0].as<double>();
      pose.y = node[1].as<double>();
      pose.z = node[2].as<double>();
      pose.qw = node[3].as<double>();
      pose.qx = node[4].as<double>();
      pose.qy = node[5].as<double>();
      pose.qz = node[6].as<double>();
    }
  } else if (node.IsMap()) {
    // Map format: {x: 0.7, y: -0.2, z: 0.7725, qw: 1.0, ...}
    pose.x = node["x"].as<double>();
    pose.y = node["y"].as<double>();
    pose.z = node["z"].as<double>();
    pose.qw = node["qw"] ? node["qw"].as<double>() : 1.0;
    pose.qx = node["qx"] ? node["qx"].as<double>() : 0.0;
    pose.qy = node["qy"] ? node["qy"].as<double>() : 0.0;
    pose.qz = node["qz"] ? node["qz"].as<double>() : 0.0;
  }

  return pose;
}

CylinderDimensions parseCylinderDims(const YAML::Node & node)
{
  if (node.IsSequence()) {
    if (node.size() != 2) {
      throw std::runtime_error("Cylinder dimensions need [height, radius]");
    }
    return {node[0].as<double>(), node[1].as<double>()};
  }

  if (node.IsMap()) {
    return {node["height"].as<double>(), node["radius"].as<double>()};
  }

  throw std::runtime_error("Cylinder dimensions must be sequence or map");
}

BoxDimensions parseBoxDims(const YAML::Node & node)
{
  if (node.IsSequence()) {
    if (node.size() != 3) {
      throw std::runtime_error("Box dimensions need [x, y, z]");
    }
    return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
  }

  if (node.IsMap()) {
    return {node["size_x"].as<double>(), node["size_y"].as<double>(), node["size_z"].as<double>()};
  }

  throw std::runtime_error("Box dimensions must be sequence or map");
}

YAML::Node loadYamlFile(const std::string & path)
{
  if (path.empty()) {
    throw std::runtime_error("YAML path is empty");
  }

  std::ifstream file(path);
  if (!file.good()) {
    throw std::runtime_error("Failed to open YAML file: " + path);
  }

  try {
    return YAML::Load(file);
  } catch (const YAML::ParserException & e) {
    throw std::runtime_error("YAML parse error in '" + path + "': " + e.what());
  } catch (const std::exception & e) {
    throw std::runtime_error("Unexpected error loading YAML '" + path + "': " + e.what());
  }
}

}  // namespace yaml_utils

}  // namespace neo_pick_2_place
