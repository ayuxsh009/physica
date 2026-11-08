cmake_minimum_required(VERSION 3.22)
project(physica_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(physica_interfaces REQUIRED)

# Pure C++ core library (no rclcpp).
add_library(physica_control_core
  src/command_stats.cpp
  src/pid_controller.cpp
  src/velocity_limiter.cpp
  src/diff_drive_kinematics.cpp
  src/odometry_integrator.cpp
  src/waypoint_follower.cpp
  src/command_arbiter.cpp
  src/periodic_loop.cpp
  src/process_stats.cpp)
find_package(Threads REQUIRED)
target_link_libraries(physica_control_core PUBLIC Threads::Threads)
set_target_properties(physica_control_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(physica_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

add_executable(command_monitor src/command_monitor_node.cpp)
target_link_libraries(command_monitor
  physica_control_core
  rclcpp::rclcpp
  ${physica_interfaces_TARGETS})

add_executable(motion_controller src/motion_controller_node.cpp)
target_link_libraries(motion_controller physica_control_core rclcpp::rclcpp rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${physica_interfaces_TARGETS})

add_executable(diff_drive_driver src/diff_drive_driver_node.cpp)
target_link_libraries(diff_drive_driver physica_control_core rclcpp::rclcpp tf2_ros::tf2_ros
  ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS physica_control_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS command_monitor motion_controller diff_drive_driver DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t test_command_stats test_pid_limiter test_kinematics_odometry
            test_follower_arbiter test_periodic_loop)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} physica_control_core)
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp physica_interfaces)
ament_package()
