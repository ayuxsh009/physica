cmake_minimum_required(VERSION 3.22)
project(physica_safety LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(physica_interfaces REQUIRED)

add_library(physica_safety_core src/safety_core.cpp)
target_include_directories(physica_safety_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(physica_safety_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(safety_controller src/safety_controller_node.cpp)
target_link_libraries(safety_controller physica_safety_core rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${physica_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS physica_safety_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS safety_controller DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_core test/test_safety_core.cpp)
  target_link_libraries(test_safety_core physica_safety_core)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
