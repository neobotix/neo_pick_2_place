/**
 * @file gripper_bridge_node.cpp
 * @brief Gripper bridge node for relaying gripper commands and managing Gazebo attachments
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

// System includes
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Third-party includes
#include <control_msgs/action/parallel_gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_gz_interfaces/srv/attach_detach.hpp>
#include <yaml-cpp/yaml.h>

namespace gripper_bridge
{

static const rclcpp::Logger LOGGER = rclcpp::get_logger("gripper_bridge");

// =============================================================================
// CONFIGURATION MANAGER
// =============================================================================

/**
 * @brief Manages configuration loading and object/task definitions
 */
class ConfigurationManager
{
public:
  /**
   * @brief Object configuration structure
   */
  struct ObjectConfig
  {
    std::string id;
    std::string gz_link_name;  // Will be set from default_gz_link_name
  };

  /**
   * @brief Task configuration structure
   */
  struct TaskConfig
  {
    std::string object_id;
    std::string gz_link_name;  // Will be set from default_gz_link_name
  };

  /**
   * @brief Constructor
   * @param config_file_path Path to YAML configuration file
   * @param default_gz_link_name Default Gazebo link name for objects
   */
  explicit ConfigurationManager(const std::string & config_file_path, 
    const std::string & default_gz_link_name = "body")
  : default_gz_link_name_(default_gz_link_name)
  {
    loadConfiguration(config_file_path);
  }

  /**
   * @brief Get all tasks
   * @return Reference to tasks vector
   */
  const std::vector<TaskConfig> & getTasks() const { return tasks_; }

  /**
   * @brief Get object by ID
   * @param id Object ID
   * @return Pointer to object config or nullptr if not found
   */
  const ObjectConfig * getObject(const std::string & id) const
  {
    auto it = objects_.find(id);
    return (it != objects_.end()) ? &it->second : nullptr;
  }

  /**
   * @brief Get Gazebo link name for object
   * @param object_id Object ID
   * @return Gazebo link name
   */
  std::string getGzLinkName(const std::string & object_id) const
  {
    // First check if object exists in tasks (takes priority)
    for (const auto & task : tasks_) {
      if (task.object_id == object_id) {
        return task.gz_link_name;
      }
    }

    // Fallback to object configuration
    const auto * obj = getObject(object_id);
    return obj ? obj->gz_link_name : default_gz_link_name_;
  }

private:
  /**
   * @brief Load configuration from YAML file
   * @param config_file_path Path to configuration file
   */
  void loadConfiguration(const std::string & config_file_path)
  {
    if (config_file_path.empty()) {
      RCLCPP_WARN(LOGGER, "No config file specified, using defaults");
      return;
    }

    try {
      YAML::Node config = YAML::LoadFile(config_file_path);
      loadObjects(config);
      loadTasks(config);

      RCLCPP_INFO(LOGGER, "Loaded configuration: %zu objects, %zu tasks",
        objects_.size(), tasks_.size());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(LOGGER, "Failed to load config file '%s': %s",
        config_file_path.c_str(), e.what());
    }
  }

  /**
   * @brief Load objects from YAML configuration
   * @param config YAML configuration node
   */
  void loadObjects(const YAML::Node & config)
  {
    if (!config["objects"] || !config["objects"].IsMap()) {
      return;
    }

    for (auto it = config["objects"].begin(); it != config["objects"].end(); ++it) {
      ObjectConfig obj;
      obj.id = it->first.as<std::string>();

      // gz_link_name is optional at object level, use default if not specified
      if (it->second["gz_link_name"]) {
        obj.gz_link_name = it->second["gz_link_name"].as<std::string>();
      } else {
        obj.gz_link_name = default_gz_link_name_;
      }

      objects_[obj.id] = obj;
    }
  }

  /**
   * @brief Load tasks from YAML configuration
   * @param config YAML configuration node
   */
  void loadTasks(const YAML::Node & config)
  {
    if (!config["tasks"] || !config["tasks"].IsSequence()) {
      return;
    }

    for (const auto & task_node : config["tasks"]) {
      TaskConfig task;
      task.object_id = task_node["object"].as<std::string>();

      // gz_link_name can be specified at task level (overrides object level)
      if (task_node["gz_link_name"]) {
        task.gz_link_name = task_node["gz_link_name"].as<std::string>();
      } else {
        // Use object's gz_link_name if available, otherwise use default
        const auto * obj = getObject(task.object_id);
        if (obj) {
          task.gz_link_name = obj->gz_link_name;
        } else {
          task.gz_link_name = default_gz_link_name_;
        }
      }

      tasks_.push_back(task);
    }
  }

  std::map<std::string, ObjectConfig> objects_;
  std::vector<TaskConfig> tasks_;
  std::string default_gz_link_name_;
};

// =============================================================================
// GAZEBO ATTACHMENT MANAGER
// =============================================================================

/**
 * @brief Manages Gazebo attach/detach operations
 */
class GazeboAttachmentManager
{
public:
  /**
   * @brief Constructor
   * @param node ROS2 node
   * @param attach_detach_service Service name for attach/detach operations
   * @param attach_command Command string for attach operations
   * @param detach_command Command string for detach operations
   * @param service_timeout Timeout for service operations
   */
  explicit GazeboAttachmentManager(rclcpp::Node::SharedPtr node,
    const std::string & attach_detach_service = "/payload/attach_detach",
    const std::string & attach_command = "attach",
    const std::string & detach_command = "detach",
    double service_timeout = 5.0)
  : node_(node),
    attach_detach_service_(attach_detach_service),
    attach_command_(attach_command),
    detach_command_(detach_command),
    service_timeout_(std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::duration<double>(service_timeout)))
  {
    initializeService();
  }

  /**
   * @brief Attach object to robot
   * @param model_name Model name to attach
   * @param link_name Link name to attach
   * @return True if successful
   */
  bool attach(const std::string & model_name, const std::string & link_name)
  {
    return performAttachDetach(model_name, link_name, attach_command_);
  }

  /**
   * @brief Detach object from robot
   * @param model_name Model name to detach
   * @param link_name Link name to detach
   * @return True if successful
   */
  bool detach(const std::string & model_name, const std::string & link_name)
  {
    return performAttachDetach(model_name, link_name, detach_command_);
  }

  /**
   * @brief Set service timeout
   * @param timeout Timeout duration
   */
  void setServiceTimeout(std::chrono::seconds timeout)
  {
    service_timeout_ = timeout;
  }

private:
  /**
   * @brief Initialize service client
   */
  void initializeService()
  {
    RCLCPP_INFO(LOGGER, "Connecting to Gazebo AttachDetach service: %s",
      attach_detach_service_.c_str());
    RCLCPP_INFO(LOGGER, "Using attach command: %s, detach command: %s",
      attach_command_.c_str(), detach_command_.c_str());

    attach_detach_client_ = node_->create_client<ros_gz_interfaces::srv::AttachDetach>(
      attach_detach_service_);

    if (!attach_detach_client_->wait_for_service(service_timeout_)) {
      RCLCPP_ERROR(LOGGER, "AttachDetach service not available, gazebo operations will fail");
    } else {
      RCLCPP_INFO(LOGGER, "Successfully connected to Gazebo AttachDetach service");
    }
  }

  /**
   * @brief Perform attach/detach operation
   * @param model_name Model name
   * @param link_name Link name
   * @param command Command to execute
   * @return True if successful
   */
  bool performAttachDetach(const std::string & model_name, const std::string & link_name,
    const std::string & command)
  {
    auto request = std::make_shared<ros_gz_interfaces::srv::AttachDetach::Request>();
    request->child_model_name = model_name;
    request->child_link_name = link_name;
    request->command = command;

    RCLCPP_INFO(LOGGER, "Preparing Gazebo %s request - Model: %s, Link: %s",
      command.c_str(), model_name.c_str(), link_name.c_str());

    // Ensure service is available
    if (!attach_detach_client_->wait_for_service(service_timeout_)) {
      RCLCPP_WARN(LOGGER, "AttachDetach service not available at execution time");
      return false;
    }

    RCLCPP_INFO(LOGGER, "AttachDetach service available, sending %s request", command.c_str());
    auto future = attach_detach_client_->async_send_request(request);

    if (!future.valid()) {
      RCLCPP_WARN(LOGGER, "Failed to send AttachDetach request (invalid future)");
      return false;
    }

    if (future.wait_for(service_timeout_) == std::future_status::ready) {
      auto response = future.get();
      if (!response->success) {
        RCLCPP_WARN(LOGGER, "Gazebo %s failed: %s", command.c_str(), response->message.c_str());
        return false;
      } else {
        RCLCPP_INFO(LOGGER, "Gazebo %s successful", command.c_str());
        return true;
      }
    } else {
      RCLCPP_WARN(LOGGER, "Gazebo %s request timed out", command.c_str());
      return false;
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<ros_gz_interfaces::srv::AttachDetach>::SharedPtr attach_detach_client_;
  std::string attach_detach_service_;
  std::string attach_command_;
  std::string detach_command_;
  std::chrono::seconds service_timeout_;
};

// =============================================================================
// GRIPPER ACTION RELAY
// =============================================================================

/**
 * @brief Relays gripper commands and manages Gazebo attachments
 */
class GripperActionRelay
{
public:
  using GoalHandle = rclcpp_action::ServerGoalHandle<control_msgs::action::ParallelGripperCommand>;
  using GoalResult = control_msgs::action::ParallelGripperCommand::Result;

  /**
   * @brief Constructor
   * @param node ROS2 node
   * @param real_topic Real gripper action topic
   * @param gazebo_manager Gazebo attachment manager
   * @param config_manager Configuration manager
   * @param close_threshold Threshold for determining if gripper is closing
   * @param action_timeout Timeout for action operations
   * @param start_target_index Starting target index
   */
  GripperActionRelay(rclcpp::Node::SharedPtr node,
    const std::string & real_topic,
    std::shared_ptr<GazeboAttachmentManager> gazebo_manager,
    std::shared_ptr<ConfigurationManager> config_manager,
    double close_threshold = 0.15,
    double action_timeout = 30.0,
    std::size_t start_target_index = 0)
  : node_(node),
    gazebo_manager_(gazebo_manager),
    config_manager_(config_manager),
    close_threshold_(close_threshold),
    action_timeout_(std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::duration<double>(action_timeout))),
    current_target_index_(start_target_index)
  {
    initializeRealClient(real_topic);
  }

  /**
   * @brief Set close threshold
   * @param threshold New threshold value
   */
  void setCloseThreshold(double threshold)
  {
    close_threshold_ = threshold;
  }

  /**
   * @brief Handle goal request
   * @param uuid Goal UUID
   * @param goal Goal message
   * @return Goal response
   */
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const control_msgs::action::ParallelGripperCommand::Goal> goal)
  {
    RCLCPP_INFO(LOGGER, "Received gripper goal - Position: %f",
      goal->command.position.empty() ? 0.0 : goal->command.position[0]);

    if (goal->command.position.empty()) {
      RCLCPP_WARN(LOGGER, "Rejecting goal - empty position command");
      return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(LOGGER, "Accepting gripper goal");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /**
   * @brief Handle goal cancellation
   * @param goal_handle Goal handle
   * @return Cancel response
   */
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_INFO(LOGGER, "Gripper goal cancellation requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  /**
   * @brief Handle accepted goal
   * @param goal_handle Goal handle
   */
  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    RCLCPP_INFO(LOGGER, "Gripper goal accepted, starting execution in background thread");
    std::thread{&GripperActionRelay::relayGoal, this, goal_handle}.detach();
  }

private:
  /**
   * @brief Initialize real gripper client
   * @param real_topic Real gripper action topic
   */
  void initializeRealClient(const std::string & real_topic)
  {
    RCLCPP_INFO(LOGGER, "Connecting to real gripper action server: %s", real_topic.c_str());

    real_client_ = rclcpp_action::create_client<control_msgs::action::ParallelGripperCommand>(
      node_, real_topic);

    if (!real_client_->wait_for_action_server(action_timeout_)) {
      RCLCPP_FATAL(LOGGER, "Real gripper action server %s not available", real_topic.c_str());
    } else {
      RCLCPP_INFO(LOGGER, "Successfully connected to real gripper action server");
    }
  }

  /**
   * @brief Relay goal to real gripper
   * @param goal_handle Goal handle
   */
  void relayGoal(std::shared_ptr<GoalHandle> goal_handle)
  {
    auto goal_msg = *(goal_handle->get_goal());
    double v = goal_msg.command.position.empty() ? 0.0 : goal_msg.command.position[0];
    RCLCPP_INFO(LOGGER, "Relaying gripper goal - Position: %f", v);

    // Send to real controller
    RCLCPP_INFO(LOGGER, "Sending goal to real gripper controller...");
    auto send_future = real_client_->async_send_goal(goal_msg);

    if (send_future.wait_for(action_timeout_) != std::future_status::ready || !send_future.get()) {
      RCLCPP_ERROR(LOGGER, "Failed to send goal to real gripper controller");
      goal_handle->abort(std::make_shared<GoalResult>());
      return;
    }

    RCLCPP_INFO(LOGGER, "Goal sent successfully, waiting for result...");
    auto result_future = real_client_->async_get_result(send_future.get());

    if (result_future.wait_for(action_timeout_) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "Timeout waiting for gripper result");
      goal_handle->abort(std::make_shared<GoalResult>());
      return;
    }

    auto wrapped_result = result_future.get();
    RCLCPP_INFO(LOGGER, "Gripper result received - Reached goal: %s",
      wrapped_result.result->reached_goal ? "true" : "false");

    if (wrapped_result.result->reached_goal) {
      processGazeboAttachment(v);
    }

    RCLCPP_INFO(LOGGER, "Gripper goal completed successfully");
    goal_handle->succeed(wrapped_result.result);
  }

  /**
   * @brief Process Gazebo attachment based on gripper position
   * @param gripper_position Current gripper position
   */
  void processGazeboAttachment(double gripper_position)
  {
    bool is_closing = gripper_position > close_threshold_;

    RCLCPP_INFO(LOGGER, "Gripper reached goal - Position: %f, Threshold: %f, Closing: %s",
      gripper_position, close_threshold_, is_closing ? "true" : "false");

    std::string current_object;
    std::string current_link;

    if (getCurrentTarget(current_object, current_link)) {
      if (is_closing) {
        if (gazebo_manager_ && gazebo_manager_->attach(current_object, current_link)) {
          // Successfully attached, move to next target for future operations
          advanceToNextTarget();
        }
      } else {
        if (gazebo_manager_) {
          gazebo_manager_->detach(current_object, current_link);
        }
        // Note: We don't advance target on detach as the object might be picked again
      }
    } else {
      RCLCPP_WARN(LOGGER, "No valid target object found for attachment/detachment");
    }
  }

  /**
   * @brief Get current target object and link
   * @param object_id Output object ID
   * @param link_name Output link name
   * @return True if target found
   */
  bool getCurrentTarget(std::string & object_id, std::string & link_name)
  {
    std::lock_guard<std::mutex> lock(target_mutex_);

    const auto & tasks = config_manager_->getTasks();
    if (tasks.empty() || current_target_index_ >= tasks.size()) {
      return false;
    }

    const auto & current_task = tasks[current_target_index_];
    object_id = current_task.object_id;
    link_name = config_manager_->getGzLinkName(object_id);

    RCLCPP_INFO(LOGGER, "Current target: Object='%s', Link='%s', Index=%zu",
      object_id.c_str(), link_name.c_str(), current_target_index_);

    return true;
  }

  /**
   * @brief Advance to next target
   */
  void advanceToNextTarget()
  {
    std::lock_guard<std::mutex> lock(target_mutex_);

    const auto & tasks = config_manager_->getTasks();
    if (current_target_index_ < tasks.size() - 1) {
      current_target_index_++;
      RCLCPP_INFO(LOGGER, "Advanced to next target index: %zu", current_target_index_);
    } else {
      RCLCPP_INFO(LOGGER, "Reached end of task list, staying at final target");
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<control_msgs::action::ParallelGripperCommand>::SharedPtr real_client_;
  std::shared_ptr<GazeboAttachmentManager> gazebo_manager_;
  std::shared_ptr<ConfigurationManager> config_manager_;

  double close_threshold_;
  std::chrono::seconds action_timeout_;
  std::size_t current_target_index_;
  std::mutex target_mutex_;
};

// =============================================================================
// MAIN GRIPPER BRIDGE CLASS
// =============================================================================

/**
 * @brief Main gripper bridge node class
 */
class GripperBridge : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   */
  explicit GripperBridge() : Node("gripper_bridge")
  {
    RCLCPP_INFO(LOGGER, "Initializing GripperBridge node...");

    declareParameters();
    loadParameters();
  }

  /**
   * @brief Initialize components and create action server
   */
  void initialize()
  {
    initializeComponents();
    createActionServer();

    RCLCPP_INFO(LOGGER, "Bridge ready: MoveIt ⇢ %s ⇢ %s",
      dummy_topic_.c_str(), real_topic_.c_str());
  }

private:
  /**
   * @brief Declare ROS2 parameters
   */
  void declareParameters()
  {
    // Topics
    declare_parameter<std::string>("dummy_topic", "/dummy_gripper_controller/gripper_cmd");
    declare_parameter<std::string>("real_topic", "/robotiq_2f_85_gripper_controller/gripper_cmd");

    // Gazebo attach/detach
    declare_parameter<bool>("enable_gazebo_attach", true);
    declare_parameter<std::string>("attach_detach_service", "/payload/attach_detach");
    declare_parameter<std::string>("attach_command", "attach");
    declare_parameter<std::string>("detach_command", "detach");
    declare_parameter<std::string>("default_gz_link_name", "body");

    // Timeouts
    declare_parameter<double>("service_timeout", 5.0);
    declare_parameter<double>("action_timeout", 30.0);

    // Gripper close rule
    declare_parameter<double>("close_threshold", 0.15);

    // Which task to start from
    declare_parameter<int>("start_target_index", 0);

    // Legacy parameter for backward compatibility
    declare_parameter<std::string>("config_file", "");
  }

  /**
   * @brief Load ROS2 parameters
   */
  void loadParameters()
  {
    // Topics
    dummy_topic_ = get_parameter("dummy_topic").as_string();
    real_topic_ = get_parameter("real_topic").as_string();

    // Gazebo attach/detach
    enable_gazebo_attach_ = get_parameter("enable_gazebo_attach").as_bool();
    attach_detach_service_ = get_parameter("attach_detach_service").as_string();
    attach_command_ = get_parameter("attach_command").as_string();
    detach_command_ = get_parameter("detach_command").as_string();
    default_gz_link_name_ = get_parameter("default_gz_link_name").as_string();

    // Timeouts
    service_timeout_ = get_parameter("service_timeout").as_double();
    action_timeout_ = get_parameter("action_timeout").as_double();

    // Gripper close rule
    close_threshold_ = get_parameter("close_threshold").as_double();

    // Which task to start from
    start_target_index_ = static_cast<std::size_t>(get_parameter("start_target_index").as_int());

    // Legacy parameter for backward compatibility
    config_file_ = get_parameter("config_file").as_string();

    RCLCPP_INFO(LOGGER, "Parameters loaded:");
    RCLCPP_INFO(LOGGER, "  Dummy topic: %s", dummy_topic_.c_str());
    RCLCPP_INFO(LOGGER, "  Real topic: %s", real_topic_.c_str());
    RCLCPP_INFO(LOGGER, "  Enable Gazebo attach: %s", enable_gazebo_attach_ ? "true" : "false");
    RCLCPP_INFO(LOGGER, "  Attach/detach service: %s", attach_detach_service_.c_str());
    RCLCPP_INFO(LOGGER, "  Attach command: %s", attach_command_.c_str());
    RCLCPP_INFO(LOGGER, "  Detach command: %s", detach_command_.c_str());
    RCLCPP_INFO(LOGGER, "  Default GZ link name: %s", default_gz_link_name_.c_str());
    RCLCPP_INFO(LOGGER, "  Service timeout: %f", service_timeout_);
    RCLCPP_INFO(LOGGER, "  Action timeout: %f", action_timeout_);
    RCLCPP_INFO(LOGGER, "  Close threshold: %f", close_threshold_);
    RCLCPP_INFO(LOGGER, "  Start target index: %zu", start_target_index_);
    if (!config_file_.empty()) {
      RCLCPP_INFO(LOGGER, "  Config file: %s", config_file_.c_str());
    }
  }

  /**
   * @brief Initialize components
   */
  void initializeComponents()
  {
    // Initialize configuration manager
    config_manager_ = std::make_shared<ConfigurationManager>(config_file_, default_gz_link_name_);

    // Initialize Gazebo attachment manager (only if enabled)
    if (enable_gazebo_attach_) {
      gazebo_manager_ = std::make_shared<GazeboAttachmentManager>(
        shared_from_this(), attach_detach_service_, attach_command_, detach_command_, service_timeout_);
    } else {
      RCLCPP_INFO(LOGGER, "Gazebo attachment disabled");
      gazebo_manager_ = nullptr;
    }

    // Initialize gripper action relay
    action_relay_ = std::make_unique<GripperActionRelay>(
      shared_from_this(), real_topic_, gazebo_manager_, config_manager_,
      close_threshold_, action_timeout_, start_target_index_);
  }

  /**
   * @brief Create action server
   */
  void createActionServer()
  {
    RCLCPP_INFO(LOGGER, "Creating dummy gripper action server: %s", dummy_topic_.c_str());

    using namespace std::placeholders;
    dummy_server_ = rclcpp_action::create_server<control_msgs::action::ParallelGripperCommand>(
      this, dummy_topic_,
      std::bind(&GripperActionRelay::handleGoal, action_relay_.get(), _1, _2),
      std::bind(&GripperActionRelay::handleCancel, action_relay_.get(), _1),
      std::bind(&GripperActionRelay::handleAccepted, action_relay_.get(), _1));

    RCLCPP_INFO(LOGGER, "Dummy gripper action server created successfully");
  }

  // Parameters
  std::string dummy_topic_;
  std::string real_topic_;
  std::string config_file_;
  bool enable_gazebo_attach_;
  std::string attach_detach_service_;
  std::string attach_command_;
  std::string detach_command_;
  std::string default_gz_link_name_;
  double service_timeout_;
  double action_timeout_;
  double close_threshold_;
  std::size_t start_target_index_;

  // Components
  std::shared_ptr<ConfigurationManager> config_manager_;
  std::shared_ptr<GazeboAttachmentManager> gazebo_manager_;
  std::unique_ptr<GripperActionRelay> action_relay_;

  // ROS interfaces
  rclcpp_action::Server<control_msgs::action::ParallelGripperCommand>::SharedPtr dummy_server_;
};

}  // namespace gripper_bridge

// =============================================================================
// MAIN FUNCTION
// =============================================================================

/**
 * @brief Main function
 * @param argc Argument count
 * @param argv Argument vector
 * @return Exit code
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<gripper_bridge::GripperBridge>();

  // Initialize components after the shared_ptr is created
  node->initialize();

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
