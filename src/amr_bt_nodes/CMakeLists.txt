cmake_minimum_required(VERSION 3.8)
project(amr_bt_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# The "is there any route at all" search, with no ROS.
add_library(route_search STATIC src/route_search.cpp)
target_include_directories(route_search PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(route_search PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The behaviour-tree plugin: bt_navigator loads it by this name (plugin_lib_names).
add_library(${PROJECT_NAME} SHARED
  src/goal_impossible.cpp src/forget_blocked_memory.cpp src/register_nodes.cpp)
target_compile_definitions(${PROJECT_NAME} PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(${PROJECT_NAME} route_search)
ament_target_dependencies(${PROJECT_NAME}
  behaviortree_cpp geometry_msgs nav2_util nav_msgs rclcpp std_srvs tf2_ros)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_route_search test/test_route_search.cpp)
  target_link_libraries(test_route_search route_search)
  ament_add_gtest(test_bt_nodes test/test_bt_nodes.cpp
    ENV AMR_BT_LIB=$<TARGET_FILE:${PROJECT_NAME}>)
  ament_target_dependencies(test_bt_nodes
    behaviortree_cpp geometry_msgs nav_msgs rclcpp std_srvs tf2_ros)
endif()

ament_package()
