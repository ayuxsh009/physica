cmake_minimum_required(VERSION 3.22)
project(physica_benchmark LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(physica_interfaces REQUIRED)

add_library(physica_benchmark_core src/proc_sampler.cpp)
target_include_directories(physica_benchmark_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

add_executable(metrics_collector src/metrics_collector_node.cpp)
target_link_libraries(metrics_collector physica_benchmark_core rclcpp::rclcpp ${physica_interfaces_TARGETS})
add_executable(latency_probe src/latency_probe_node.cpp)
target_link_libraries(latency_probe rclcpp::rclcpp ${physica_interfaces_TARGETS})

install(TARGETS metrics_collector latency_probe DESTINATION lib/${PROJECT_NAME})
install(TARGETS physica_benchmark_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_proc_sampler test/test_proc_sampler.cpp)
  target_link_libraries(test_proc_sampler physica_benchmark_core)
endif()
ament_package()
