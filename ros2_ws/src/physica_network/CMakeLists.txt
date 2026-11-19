cmake_minimum_required(VERSION 3.22)
project(physica_network LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(physica_interfaces REQUIRED)
find_package(Threads REQUIRED)

add_library(physica_network_core
  src/crc32.cpp src/protocol.cpp src/frame_codec.cpp src/tcp_server.cpp src/gateway_core.cpp)
target_include_directories(physica_network_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(physica_network_core PUBLIC Threads::Threads)
set_target_properties(physica_network_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(network_gateway src/network_gateway_node.cpp)
target_link_libraries(network_gateway physica_network_core rclcpp::rclcpp ${physica_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS physica_network_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS network_gateway DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t test_codec test_gateway_core test_tcp_server)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} physica_network_core)
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
