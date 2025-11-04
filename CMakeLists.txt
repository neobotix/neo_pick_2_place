cmake_minimum_required(VERSION 3.8)
project(neo_pick_2_place)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(urdfdom REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
# Include directories
include_directories(include)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/config_types.cpp")
  set(LIBRARY_SOURCES
    src/config_types.cpp
    src/task_factories.cpp
    src/mtc_pick_place_node.cpp
  )
  set(EXECUTABLE_SOURCES
    src/main.cpp
  )
  message(STATUS "Using refactored code structure")
else()

set(LIBRARY_SOURCES
    src/mtc_pick_place_single.cpp
  )
  set(EXECUTABLE_SOURCES
    src/main_single.cpp
  )
  message(STATUS "Using single file structure")
endif()

# Add library
add_library(${PROJECT_NAME}_lib ${LIBRARY_SOURCES})

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  rclcpp_action
  geometry_msgs
  moveit_msgs
  moveit_task_constructor_msgs
  shape_msgs
  std_msgs
  trajectory_msgs
  control_msgs
  ros_gz_interfaces
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  Eigen3
  yaml-cpp
)

target_link_libraries(${PROJECT_NAME}_lib
  ${YAML_CPP_LIBRARIES}
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC ${YAML_CPP_INCLUDE_DIRS})
target_compile_options(${PROJECT_NAME}_lib PUBLIC ${YAML_CPP_CFLAGS_OTHER})

# Add executable
add_executable(${PROJECT_NAME}_node ${EXECUTABLE_SOURCES})

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_lib
)

# Add gripper bridge node
add_executable(gripper_bridge_node src/gripper_bridge_node.cpp)

ament_target_dependencies(gripper_bridge_node
  rclcpp
  rclcpp_action
  control_msgs
  ros_gz_interfaces
  yaml-cpp
)

target_link_libraries(gripper_bridge_node
  ${YAML_CPP_LIBRARIES}
)

target_include_directories(gripper_bridge_node PUBLIC ${YAML_CPP_INCLUDE_DIRS})
target_compile_options(gripper_bridge_node PUBLIC ${YAML_CPP_CFLAGS_OTHER})

# Install targets
install(TARGETS
  ${PROJECT_NAME}_lib
  ${PROJECT_NAME}_node
  gripper_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/
  DESTINATION include/
)

# Install configs
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/configs")
  install(DIRECTORY configs/
    DESTINATION share/${PROJECT_NAME}/configs/
  )
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
