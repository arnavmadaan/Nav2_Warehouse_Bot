cmake_minimum_required(VERSION 3.8)
project(amr_costmap_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)

# The memory maths, with no ROS: what the unit tests cover.
add_library(blocked_memory STATIC src/blocked_memory.cpp)
target_include_directories(blocked_memory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
set_target_properties(blocked_memory PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The Nav2 plugin.
add_library(${PROJECT_NAME} SHARED src/blocked_aisle_layer.cpp)
target_link_libraries(${PROJECT_NAME} blocked_memory)
ament_target_dependencies(${PROJECT_NAME} nav2_costmap_2d nav_msgs pluginlib rclcpp std_srvs)
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)

install(TARGETS ${PROJECT_NAME} blocked_memory
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_blocked_memory test/test_blocked_memory.cpp)
  target_link_libraries(test_blocked_memory blocked_memory)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_package()
