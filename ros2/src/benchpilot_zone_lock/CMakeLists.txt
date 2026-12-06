cmake_minimum_required(VERSION 3.16)
project(benchpilot_zone_lock LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(benchpilot_interfaces REQUIRED)

add_executable(zone_lock_server src/zone_lock_server.cpp)
target_include_directories(zone_lock_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(zone_lock_server PUBLIC
  rclcpp::rclcpp
  ${benchpilot_interfaces_TARGETS})

install(TARGETS zone_lock_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_zone_table test/test_zone_table.cpp)
  target_include_directories(test_zone_table PRIVATE include)
endif()

ament_package()
