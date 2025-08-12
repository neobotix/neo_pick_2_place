/**
 * @file main.cpp
 * @brief Main entry point for the MTC pick and place node
 * @author Adarsh Karan K P, Neobotix GmbH
 * @date 2025
 */

#include "neo_pick_2_place/mtc_pick_place_node.hpp"
#include <rclcpp/rclcpp.hpp>
#include <thread>

/**
 * @brief Main function for MTC pick and place node
 * @param argc Number of command line arguments
 * @param argv Command line arguments
 * @return Exit code (0 for success, 1 for failure)
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    // Create node
    auto node = std::make_shared<neo_pick_2_place::MTCPickPlaceNode>();

    // Initialize configuration and planning scene
    if (!node->initialize()) {
      RCLCPP_FATAL(rclcpp::get_logger("main"), "Node initialization failed");
      return 1;
    }

    // Setup multi-threaded executor
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node->getNodeBaseInterface());

    // Start spinning in separate thread
    std::thread spin_thread([&executor]() {
      executor.spin();
    });

    // Execute all tasks
    RCLCPP_INFO(rclcpp::get_logger("main"), "Starting task execution...");
    node->executeAllTasks();

    // Cleanup
    executor.cancel();
    spin_thread.join();

    RCLCPP_INFO(rclcpp::get_logger("main"), "All tasks completed successfully");

  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("main"), "Fatal error: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
