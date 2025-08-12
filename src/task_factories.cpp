/**
 * @file task_factories.cpp
 * @brief Implementation of task factories for MTC pick and place operations
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

// System includes
#include <memory>
#include <string>
#include <vector>

// Third-party includes
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/task_constructor/cost_terms.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/stages/generate_place_pose.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

// Project includes
#include "neo_pick_2_place/task_factories.hpp"

namespace neo_pick_2_place
{

// =============================================================================
// INTERNAL HELPER FUNCTIONS
// =============================================================================

namespace detail
{

/**
 * @brief Compute approach offset transform for grasp/place operations
 * @param orientation The grasp orientation (vertical/horizontal)
 * @param object_config The object configuration containing dimensions
 * @param robot_params The robot parameters containing grasp offsets
 * @return Eigen::Isometry3d The computed transform
 */
Eigen::Isometry3d computeApproachOffset(
  TaskConfig::GraspOrientation orientation,
  const ObjectConfig & object_config,
  const RobotParams & robot_params)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();

  if (orientation == TaskConfig::GraspOrientation::Vertical) {
    // Calculate object height based on type
    double object_height = 0.0;
    if (object_config.type == ObjectConfig::Type::Cylinder) {
      object_height = object_config.cylinder.height;
    } 
    else if (object_config.type == ObjectConfig::Type::Box) {
      object_height = object_config.box.z;
    }

    // Compute total vertical offset
    double base_offset = robot_params.grasp_offsets.vertical_z_offset;
    double total_z_offset = base_offset + (object_height / 2.0);

    // Create rotation (180° about Y-axis) and translation
    Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()));
    transform.linear() = q.toRotationMatrix();
    transform.translation() = Eigen::Vector3d(0, 0, total_z_offset);
  } 
   
  else {
    // Calculate object radius based on type
    double object_radius = 0.0;

    if (object_config.type == ObjectConfig::Type::Cylinder) {
      object_radius = object_config.cylinder.radius;
    } 
    else if (object_config.type == ObjectConfig::Type::Box) {
      object_radius = object_config.box.x / 2.0;
    }

    // Compute horizontal offset
    double base_offset = robot_params.grasp_offsets.horizontal_z_offset;
    double total_offset = object_radius + base_offset;

    // Create rotation (-90° about Y-axis) and translation
    Eigen::Quaterniond q(Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitY()));
    transform.linear() = q.toRotationMatrix();
    transform.translation() = Eigen::Vector3d(0, 0, total_offset);
  }

  return transform;
}

}  // namespace detail

// =============================================================================
// PLANNER FACTORY IMPLEMENTATION
// =============================================================================

PlannerFactory::PlannerFactory(const RobotParams & params, rclcpp::Node::SharedPtr node)
: params_(params), node_(node)
{
}

std::shared_ptr<mtc::solvers::CartesianPath> PlannerFactory::createCartesianPlanner() const
{
  auto planner = std::make_shared<mtc::solvers::CartesianPath>();
  planner->setMaxVelocityScalingFactor(params_.cartesian.velocity);
  planner->setMaxAccelerationScalingFactor(params_.cartesian.acceleration);
  planner->setStepSize(params_.cartesian.step);
  return planner;
}

std::shared_ptr<mtc::solvers::JointInterpolationPlanner> PlannerFactory::createInterpolationPlanner() const
{
  auto planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  planner->setMaxVelocityScalingFactor(params_.interpolation.velocity);
  planner->setMaxAccelerationScalingFactor(params_.interpolation.acceleration);
  return planner;
}

std::shared_ptr<mtc::solvers::PipelinePlanner> PlannerFactory::createSamplingPlanner() const
{
  auto planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  planner->setMaxVelocityScalingFactor(params_.sampling.velocity);
  planner->setMaxAccelerationScalingFactor(params_.sampling.acceleration);
  return planner;
}

// =============================================================================
// PICK TASK FACTORY IMPLEMENTATION
// =============================================================================

PickTaskFactory::PickTaskFactory(const RobotParams & params,
  const PlannerFactory & planner_factory,
  const GripperController & gripper_controller,
  rclcpp::Node::SharedPtr node)
: params_(params), planner_factory_(planner_factory), gripper_controller_(gripper_controller), node_(node)
{
}

std::unique_ptr<mtc::SerialContainer> PickTaskFactory::createPickContainer(
  const std::string & target_object,
  const ObjectConfig & object_config,
  const TaskConfig::GraspOrientation & grasp_orientation,
  mtc::Stage * current_state_ptr,
  mtc::Stage *& attach_stage_out,
  const mtc::Task & task) const
{
  auto pick_container = std::make_unique<mtc::SerialContainer>("pick object");
  task.properties().exposeTo(pick_container->properties(), {"eef", "group", "ik_frame"});
  pick_container->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

  auto cartesian_planner = planner_factory_.createCartesianPlanner();
  auto interpolation_planner = planner_factory_.createInterpolationPlanner();

  /* ========================================================================== */
  /*                             APPROACH OBJECT STAGE                          */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
    stage->properties().set("marker_ns", "approach_object");
    stage->properties().set("link", params_.ik_frame);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    stage->setMinMaxDistance(0.05, 0.1);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = params_.ik_frame;
    vec.vector.z = 1.0;
    stage->setDirection(vec);
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                        GRASP ORIENTATION FALLBACK STAGE                    */
  /* ========================================================================== */
  {
    auto grasp_fallback = std::make_unique<mtc::Fallbacks>("grasp orientation fallback");
    pick_container->properties().exposeTo(grasp_fallback->properties(), {"eef", "group", "ik_frame"});
    grasp_fallback->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

    auto addGraspOrientation = [&](TaskConfig::GraspOrientation orientation, const std::string & name) {
      auto gen_grasp = std::make_unique<mtc::stages::GenerateGraspPose>("generate " + name + " grasp");
      gen_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
      gen_grasp->properties().set("marker_ns", "grasp_pose");
      gen_grasp->setPreGraspPose(params_.gripper_open_pose);
      gen_grasp->setObject(target_object);
      gen_grasp->setAngleDelta(M_PI / 12);
      gen_grasp->setMonitoredStage(current_state_ptr);

      auto ik_stage = std::make_unique<mtc::stages::ComputeIK>(name + " grasp IK", std::move(gen_grasp));
      ik_stage->setMaxIKSolutions(12);
      ik_stage->setMinSolutionDistance(0.1);

      auto grasp_offset = detail::computeApproachOffset(orientation, object_config, params_);
      ik_stage->setIKFrame(grasp_offset, params_.ik_frame);
      ik_stage->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
      ik_stage->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});

      grasp_fallback->insert(std::move(ik_stage));
    };

    if (grasp_orientation == TaskConfig::GraspOrientation::Vertical ||
      grasp_orientation == TaskConfig::GraspOrientation::Both) {
      addGraspOrientation(TaskConfig::GraspOrientation::Vertical, "vertical");
    }

    if (grasp_orientation == TaskConfig::GraspOrientation::Horizontal ||
      grasp_orientation == TaskConfig::GraspOrientation::Both) {
      addGraspOrientation(TaskConfig::GraspOrientation::Horizontal, "horizontal");
    }

    pick_container->insert(std::move(grasp_fallback));
  }

  /* ========================================================================== */
  /*                    ALLOW COLLISION (HAND, OBJECT) STAGE                    */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
    stage->allowCollisions(target_object, getGroupLinks(params_.hand_group, task), true);
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                              CLOSE HAND STAGE                              */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
    stage->setGroup(params_.hand_group);

    double object_size = object_config.getGraspSize();
    auto joint_goals = gripper_controller_.getJointMap(object_size);
    stage->setGoal(joint_goals);
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                 ALLOW COLLISION (OBJECT, TABLE) STAGE                     */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (object,table)");
    std::vector<std::string> table_objects = {"simple_table"};
    for (const auto & obj : table_objects) {
      stage->allowCollisions(target_object, std::vector<std::string>{obj}, true);
    }
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                              ATTACH OBJECT STAGE                           */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
    stage->attachObject(target_object, params_.ik_frame);
    attach_stage_out = stage.get();
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                              LIFT OBJECT STAGE                             */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
    stage->properties().set("marker_ns", "lift_object");
    stage->setIKFrame(params_.ik_frame);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    stage->setMinMaxDistance(0.03, 0.13);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = params_.table_frame;
    vec.vector.z = 1.0;
    stage->setDirection(vec);
    pick_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                FORBID COLLISION (OBJECT, SCENE) STAGE                     */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (object,scene)");
    std::vector<std::string> scene_objects = {
      "simple_table", "simple_shelf_bottom", "simple_shelf_top", "simple_shelf_back"
    };
    for (const auto & obj : scene_objects) {
      stage->allowCollisions(target_object, std::vector<std::string>{obj}, false);
    }
    pick_container->insert(std::move(stage));
  }

  return pick_container;
}



std::vector<std::string> PickTaskFactory::getGroupLinks(const std::string & group, const mtc::Task & task) const
{
  const auto * jmg = task.getRobotModel()->getJointModelGroup(group);
  return jmg ? jmg->getLinkModelNamesWithCollisionGeometry() : std::vector<std::string>{};
}

// =============================================================================
// PLACE TASK FACTORY IMPLEMENTATION
// =============================================================================

PlaceTaskFactory::PlaceTaskFactory(const RobotParams & params,
  const PlannerFactory & planner_factory)
: params_(params), planner_factory_(planner_factory)
{
}

std::unique_ptr<mtc::SerialContainer> PlaceTaskFactory::createPlaceContainer(
  const std::string & target_object,
  const ObjectConfig & object_config,
  const TaskConfig::GraspOrientation & grasp_orientation,
  const Pose7 & place_pose,
  mtc::Stage * attach_stage,
  const mtc::Task & task) const
{
  auto place_container = std::make_unique<mtc::SerialContainer>("place object");
  task.properties().exposeTo(place_container->properties(), {"eef", "group", "ik_frame"});
  place_container->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

  auto cartesian_planner = planner_factory_.createCartesianPlanner();
  auto interpolation_planner = planner_factory_.createInterpolationPlanner();

  /* ========================================================================== */
  /*                 ALLOW COLLISION (OBJECT, SCENE) STAGE                     */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (object,scene)");
    for (const auto & obj : {"simple_table", "simple_shelf_bottom", "simple_shelf_top", "simple_shelf_back"}) {
      stage->allowCollisions(target_object, std::vector<std::string>{obj}, true);
    }
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                              LOWER OBJECT STAGE                            */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
    stage->properties().set("marker_ns", "lower_object");
    stage->properties().set("link", params_.ik_frame);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    stage->setMinMaxDistance(0.01, 0.15);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = params_.table_frame;
    vec.vector.z = -1.0;
    stage->setDirection(vec);
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                    PLACE ORIENTATION FALLBACK STAGE                       */
  /* ========================================================================== */
  {
    auto place_fallback = std::make_unique<mtc::Fallbacks>("place orientation fallback");
    place_container->properties().exposeTo(place_fallback->properties(), {"eef", "group", "ik_frame"});
    place_fallback->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

    double target_object_height = 0.0;
    if (object_config.type == ObjectConfig::Type::Cylinder) {
      target_object_height = object_config.cylinder.height;
    } else if (object_config.type == ObjectConfig::Type::Box) {
      target_object_height = object_config.box.z;
    }

    auto addPlaceOrientation = [&, target_object_height](TaskConfig::GraspOrientation orientation, const std::string & name) {
      auto gen_place = std::make_unique<mtc::stages::GeneratePose>("generate " + name + " place pose");
      gen_place->properties().configureInitFrom(mtc::Stage::PARENT);
      gen_place->properties().set("marker_ns", "place_pose");
      gen_place->setMonitoredStage(attach_stage);

      geometry_msgs::msg::PoseStamped target_pose;
      target_pose.header.frame_id = params_.table_frame;
      target_pose.pose = place_pose.toROSPose();
      if (object_config.type == ObjectConfig::Type::Cylinder) {
        target_pose.pose.position.z += target_object_height / 2.0;
      } else if (object_config.type == ObjectConfig::Type::Box) {
        target_pose.pose.position.z += target_object_height / 2.0;
      }
      gen_place->setPose(target_pose);

      auto ik_stage = std::make_unique<mtc::stages::ComputeIK>(name + " place IK", std::move(gen_place));
      ik_stage->setMaxIKSolutions(12);
      ik_stage->setMinSolutionDistance(0.1);
      ik_stage->setIKFrame(detail::computeApproachOffset(orientation, object_config, params_), params_.ik_frame);
      ik_stage->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
      ik_stage->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});

      place_fallback->insert(std::move(ik_stage));
    };

    if (grasp_orientation == TaskConfig::GraspOrientation::Vertical ||
      grasp_orientation == TaskConfig::GraspOrientation::Both) {
      addPlaceOrientation(TaskConfig::GraspOrientation::Vertical, "vertical");
    }

    if (grasp_orientation == TaskConfig::GraspOrientation::Horizontal ||
      grasp_orientation == TaskConfig::GraspOrientation::Both) {
      addPlaceOrientation(TaskConfig::GraspOrientation::Horizontal, "horizontal");
    }

    place_container->insert(std::move(place_fallback));
  }

  /* ========================================================================== */
  /*                              OPEN HAND STAGE                               */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage->setGroup(params_.hand_group);
    stage->setGoal(params_.gripper_open_pose);
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                FORBID COLLISION (HAND, OBJECT) STAGE                      */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
    stage->allowCollisions(target_object, getGroupLinks(params_.hand_group, task), false);
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                              DETACH OBJECT STAGE                           */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
    stage->detachObject(target_object, params_.ik_frame);
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                FORBID COLLISION (OBJECT, SCENE) STAGE                     */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (object,scene)");
    for (const auto & obj : {"simple_table", "simple_shelf_bottom", "simple_shelf_top", "simple_shelf_back"}) {
      stage->allowCollisions(target_object, std::vector<std::string>{obj}, false);
    }
    place_container->insert(std::move(stage));
  }

  /* ========================================================================== */
  /*                                 RETREAT STAGE                              */
  /* ========================================================================== */
  {
    auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
    stage->properties().set("marker_ns", "retreat");
    stage->properties().set("link", params_.ik_frame);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    stage->setMinMaxDistance(0.01, 0.3);
    stage->setTimeout(10.0);
    stage->setProperty("max_attempts", 5);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = params_.table_frame;
    vec.vector.x = -0.5;
    stage->setDirection(vec);
    place_container->insert(std::move(stage));
  }

  return place_container;
}



std::vector<std::string> PlaceTaskFactory::getGroupLinks(const std::string & group, const mtc::Task & task) const
{
  const auto * jmg = task.getRobotModel()->getJointModelGroup(group);
  return jmg ? jmg->getLinkModelNamesWithCollisionGeometry() : std::vector<std::string>{};
}

// =============================================================================
// MTC TASK BUILDER IMPLEMENTATION
// =============================================================================

MTCTaskBuilder::MTCTaskBuilder(const RobotParams & params,
  const PlannerFactory & planner_factory,
  const PickTaskFactory & pick_factory,
  const PlaceTaskFactory & place_factory)
: params_(params), planner_factory_(planner_factory),
  pick_factory_(pick_factory), place_factory_(place_factory)
{
}

mtc::Task MTCTaskBuilder::buildPickPlaceTask(const TaskConfig & task_config,
  const ObjectConfig & object_config,
  rclcpp::Node::SharedPtr node) const
{
  mtc::Task task;
  task.stages()->setName("pick_place_task");
  task.loadRobotModel(node);
  task.setCostTerm(std::make_unique<moveit::task_constructor::cost::PathLength>());

  if (!task.getRobotModel()) {
    RCLCPP_ERROR(logger_, "Failed to load robot model!");
    throw std::runtime_error("Robot model loading failed");
  }

  if (!task.getRobotModel()->hasJointModelGroup(params_.arm_group)) {
    RCLCPP_ERROR(logger_, "Arm group '%s' not found in robot model!", params_.arm_group.c_str());
    throw std::runtime_error("Invalid arm group name");
  }

  if (!task.getRobotModel()->hasJointModelGroup(params_.hand_group)) {
    RCLCPP_ERROR(logger_, "Hand group '%s' not found in robot model!", params_.hand_group.c_str());
    throw std::runtime_error("Invalid hand group name");
  }

  task.setProperty("group", params_.arm_group);
  task.setProperty("eef", params_.eef_name);
  task.setProperty("ik_frame", params_.ik_frame);
  task.setProperty("hand", params_.hand_group);

  mtc::Stage * current_state_ptr = nullptr;
  mtc::Stage * attach_object_stage = nullptr;

  auto sampling_planner = planner_factory_.createSamplingPlanner();
  auto interpolation_planner = planner_factory_.createInterpolationPlanner();
  auto cartesian_planner = planner_factory_.createCartesianPlanner();

  /* ================================================================================================ */
  /*                                                                                                */
  /*                                    CURRENT STATE STAGE                                          */
  /*                                                                                                */
  /* ================================================================================================ */
  {
    auto stage = std::make_unique<mtc::stages::CurrentState>("current");
    auto applicability_filter =
      std::make_unique<mtc::stages::PredicateFilter>("applicability test", std::move(stage));
    applicability_filter->setPredicate([object = task_config.object_id](const moveit::task_constructor::SolutionBase & s, std::string & comment) {
      if (s.start()->scene()->getCurrentState().hasAttachedBody(object)) {
        comment = "object with id '" + object + "' is already attached and cannot be picked";
        return false;
      }
      return true;
    });
    task.add(std::move(applicability_filter));
  }

  /* ================================================================================================ */
  /*                                       OPEN HAND STAGE                                           */
  /* ================================================================================================ */
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage->setGroup(params_.hand_group);
    stage->setGoal(params_.gripper_open_pose);
    current_state_ptr = stage.get();
    task.add(std::move(stage));
  }

  /* ================================================================================================ */
  /*                                    MOVE TO PICK STAGE                                           */
  /* ================================================================================================ */
  {
    auto stage = std::make_unique<mtc::stages::Connect>(
      "move to pick",
      mtc::stages::Connect::GroupPlannerVector{{params_.arm_group, sampling_planner}});
    stage->setTimeout(20.0);
    stage->properties().set("merge_mode", mtc::stages::Connect::SEQUENTIAL);
    stage->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage));
  }

  /* ================================================================================================ */
  /*                                                                                                */
  /*                                      PICK CONTAINER                                             */
  /*                                                                                                */
  /* ================================================================================================ */
  {
    auto pick_container = pick_factory_.createPickContainer(
      task_config.object_id, object_config, task_config.grasp_orientation,
      current_state_ptr, attach_object_stage, task);
    task.add(std::move(pick_container));
  }

  /* ================================================================================================ */
  /*                                   MOVE TO PLACE STAGE                                           */
  /* ================================================================================================ */
  {
    auto stage = std::make_unique<mtc::stages::Connect>(
      "move to place",
      mtc::stages::Connect::GroupPlannerVector{{params_.arm_group, sampling_planner}});
    stage->setTimeout(20.0);
    stage->properties().set("merge_mode", mtc::stages::Connect::SEQUENTIAL);
    stage->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage));
  }

  /* ================================================================================================ */
  /*                                                                                                */
  /*                                     PLACE CONTAINER                                             */
  /*                                                                                                */
  /* ================================================================================================ */
  {
    auto place_container = place_factory_.createPlaceContainer(
      task_config.object_id, object_config, task_config.grasp_orientation,
      task_config.place_pose, attach_object_stage, task);
    task.add(std::move(place_container));
  }

  /* ================================================================================================ */
  /*                                                                                                */
  /*                                     RETURN HOME STAGE                                           */
  /*                                                                                                */
  /* ================================================================================================ */
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("return home", sampling_planner);
    stage->setGroup(params_.arm_group);
    stage->setGoal(params_.ready_pose);
    stage->setTimeout(20.0);
    task.add(std::move(stage));
  }

  RCLCPP_INFO(logger_, "Built pick-place task for object: %s", task_config.object_id.c_str());
  return task;
}

}  // namespace neo_pick_2_place
